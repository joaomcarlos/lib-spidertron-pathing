--- CONTRACT
--- Pathfinding and movement execution for one vehicle record.
--- Goals: the entity starts moving immediately (vanilla autopilot), then the
--- route is refined async via surface.request_path so it routes around
--- impassable tiles instead of pushing into them; when the entity's own
--- position is wedged the request retries from odd-indexed leg origins
--- with each leg's collision mask. Stalls are detected and re-paths
--- issued.
---
--- Library module: no control.lua, no event registrations, no lifecycle
--- hooks. Consumers require("__lib-spidertron-pathing__.nav"), keep
--- per-entity records shaped {entity=LuaEntity, nav=<lib-owned table>},
--- and wire three entry points:
---   on_script_path_request_finished -> Pathing.take_request(event.id) to
---     find the owning record (nil = a request this lib never made), then
---     Pathing.on_path_finished(rec, event)
---   on_spider_command_completed     -> Pathing.on_command_completed(rec)
---   a per-record tick loop          -> Pathing.tick(rec)
local Util = require("__lib-spidertron-pathing__.lib.util")

local Pathing = {}

local STALL_TICKS = 120        --- ~2s of ~zero speed while far from goal -> stalled
local STALL_SPEED = 0.05       --- |speed| below this counts as stopped
local STALL_GOAL_DIST_SQ = 36  --- stall watchdog only watches beyond ~6 tiles
local MAX_REPATHS = 3          --- stall-driven re-requests before giving up
local MAX_RETRIES = 2          --- re-requests after failed/try_again results
local ARRIVE_DIST_SQ = 16      --- ~4 tiles
local WAYPOINT_REACH_SQ = 9    --- waypoint counts as reached within ~3 tiles
local MIN_PATH_DIST_SQ = 400   --- closer than ~20 tiles: vanilla autopilot is enough
local REQUEST_TIMEOUT = 300    --- ~5s: a request older than this is treated as lost
local REQUEST_FAIL_COOLDOWN = 1200 --- ~20s between re-requests after an API rejection
local FAIL_LOG_INTERVAL = 3600 --- per unique failure reason: at most one log line/minute
local GOAL_BLACKLIST_TTL = 18000 --- ~5min: must outlast a fallback round-trip or the next spider just retries the dead goal
local GOAL_KEY_Q = 8            --- goal positions quantized to 8-tile cells
local STUCK_TICKS = 180         --- ~3s window for the position watchdog
local STUCK_DIST_SQ = 2.25      --- moved <1.5 tiles inside the window = stuck
local SHARE_JOIN_RADIUS = 64    --- join only when the shared path passes within ~64 tiles
local SHARE_TTL = 1200          --- ~20s: a completed shared route serves late followers
local SHARE_PENDING_TIMEOUT = REQUEST_TIMEOUT + 120 --- leader lost: followers take over
local SHARE_PRUNE_INTERVAL = 300 --- ticks between sweeping expired shared routes

--- Lib-owned persistent state, namespaced so consumers' storage keys stay
--- untouched. Both tables are created lazily — the lib owns no lifecycle,
--- so nothing may run at init/load time.
local function lib_storage()
  storage.lib_pathing = storage.lib_pathing or {}
  return storage.lib_pathing
end

local function request_map()
  local s = lib_storage()
  s.requests = s.requests or {}
  return s.requests
end

local function blacklist_map()
  local s = lib_storage()
  s.blacklist = s.blacklist or {}
  return s.blacklist
end

local function goal_key(surface_index, pos)
  return surface_index .. ":" .. math.floor(pos.x / GOAL_KEY_Q) .. ":" .. math.floor(pos.y / GOAL_KEY_Q)
end

local function goal_blacklisted(entity, pos)
  local s = storage.lib_pathing
  local bl = s and s.blacklist
  local t = bl and bl[goal_key(entity.surface.index, pos)]
  return t ~= nil and (game.tick - t) < GOAL_BLACKLIST_TTL
end

--- Collision mask for the default spider path requests. `player` is the
--- layer that makes a tile impassable to a walker: deep water, lava,
--- ammonia ocean and out-of-map all carry it, while Fulgora oil ocean and
--- Gleba shallows lack it — spiders walk those (crust, reduced speed).
--- colliding_with_tiles_only ignores every entity: legs step over cliffs,
--- trees, buildings, trains. consider_tile_transitions checks the box
--- center rather than the whole box, so the torso may overhang a shoreline
--- while legs stay on land.
local SPIDER_PATH_MASK = {
  layers = {["player"] = true},
  colliding_with_tiles_only = true,
  consider_tile_transitions = true,
}

--- Legs of a spider vehicle, nil for non-spider callers (the API errors
--- off SpiderVehicle — a documented failure mode, not defensive niling).
local function spider_legs(entity)
  local ok, legs = pcall(function()
    return entity.get_spider_legs()
  end)
  if ok then
    return legs
  end
end

--- Collision mask for a leg-origin request: the leg's own mask plus the
--- tiles-only/transition flags from SPIDER_PATH_MASK. A leg that already
--- collides with `player`-layer tiles gets an empty mask instead: no
--- layers set means it collides with nothing, so the pathfinder
--- straight-lines — on_path_finished rejects any returned route that
--- crosses a `player`-layer blocked tile. (The 1.1-era
--- `large_entity` layer SE used for this is not registered in 2.x;
--- request_path rejects unknown layer names.)
local function leg_path_mask(leg)
  local layers = leg.prototype.collision_mask.layers
  if layers and layers["player"] then
    layers = {}
  end
  return {
    layers = layers,
    colliding_with_tiles_only = true,
    consider_tile_transitions = true,
  }
end

--- Request origin for nav.origin_idx: 0 is the entity itself, 1..N are the
--- odd-indexed legs (1,3,5,...). Legs straddle obstacles, so a leg origin
--- succeeds where the wedged torso origin fails. A vanished origin resets
--- to the entity.
local function path_origin(rec)
  local nav = rec.nav
  local entity = rec.entity
  local opts = nav.opts or {}
  local idx = nav.origin_idx or 0
  if idx > 0 then
    local legs = spider_legs(entity)
    local leg = legs and legs[idx * 2 - 1]
    if leg and leg.valid then
      return leg.position, leg.prototype.collision_box, leg_path_mask(leg)
    end
    nav.origin_idx = 0
  end
  return entity.position, entity.prototype.collision_box,
    opts.collision_mask or SPIDER_PATH_MASK
end

--- Advance nav.origin_idx to the next valid odd-indexed leg. False when
--- every leg has been tried (or the entity has none).
local function next_leg_origin(entity, nav)
  local legs = spider_legs(entity)
  if not legs then
    return false
  end
  local idx = (nav.origin_idx or 0) + 1
  while true do
    local leg = legs[idx * 2 - 1]
    if not leg then
      return false
    end
    if leg.valid then
      nav.origin_idx = idx
      return true
    end
    idx = idx + 1
  end
end

--- Snap a goal sitting on blocked terrain to the nearest spot a leg can
--- stand. find_non_colliding_position models the leg's real box and mask,
--- so shorelines the tile probe in nearest_land can miss still resolve.
--- Falls back to the ring scan for legless callers or no spot found.
local function snap_goal(entity, goal)
  local legs = spider_legs(entity)
  if legs and legs[1] and legs[1].valid then
    local pos = entity.surface.find_non_colliding_position(legs[1].name, goal, 10, 2)
    if pos then
      return pos
    end
  end
  return Util.nearest_land(entity.surface, goal, 32)
end

local function same_pos(a, b)
  return a and b and math.abs(a.x - b.x) < 0.75 and math.abs(a.y - b.y) < 0.75
end

local function copy_position(pos)
  return {x = pos.x or pos[1], y = pos.y or pos[2]}
end

--- autopilot_destination write that records what we set in nav.dest_set
--- ({x,y}, or false for a clear). on_path_finished compares the live
--- destination against this to catch a player or another mod taking over
--- while a request was in flight.
local function set_autopilot(entity, nav, dest)
  local ok = pcall(function()
    entity.autopilot_destination = dest
  end)
  if ok and nav then
    nav.dest_set = dest and {x = dest.x, y = dest.y} or false
  end
  return ok
end

--- Vehicle hooks: spidertron defaults, overridable per order via opts so
--- future non-spider callers can plug in their own accessors.
local function entity_speed(entity, opts)
  if opts and opts.speed_fn then
    return math.abs(opts.speed_fn(entity) or 0)
  end
  return math.abs(entity.speed or 0)
end

local function stop_entity(entity, opts)
  if opts and opts.stop_fn then
    opts.stop_fn(entity)
    return
  end
  entity.stop_spider()
end

--- Normalize order_move opts once; the result rides on nav.opts so tick,
--- on_path_finished and cancel reuse the same settings for the whole leg.
--- A bare string opts is accepted as shorthand for {purpose = string}.
local function resolve_opts(opts)
  if type(opts) == "string" then
    opts = {purpose = opts}
  end
  opts = opts or {}
  return {
    purpose = opts.purpose,
    collision_mask = opts.collision_mask or SPIDER_PATH_MASK,
    snap_to_land = opts.snap_to_land ~= false,
    min_path_dist_sq = opts.min_path_dist_sq or MIN_PATH_DIST_SQ,
    share_path = opts.share_path ~= false,
    request_tag = opts.request_tag,
    speed_fn = opts.speed_fn,
    stop_fn = opts.stop_fn,
  }
end

--- Shared routes: several records ordered to the same destination share one
--- path request. The first requester (owner) paths to the goal; once that
--- finishes its thinned waypoints become the canonical route. Followers wait
--- for the owner instead of queuing their own full request, then either join
--- the route directly (short hop) or request a path only to the closest
--- waypoint on it (within SHARE_JOIN_RADIUS) and splice the remaining
--- canonical suffix behind that meeting point. Keep expiry in storage so
--- joining clients make the same decisions as clients already playing.
local function shared_map()
  local s = lib_storage()
  s.shared = s.shared or {}
  return s.shared
end

local function mask_key(mask)
  local parts = {}
  for k, v in pairs(mask or {}) do
    if k ~= "layers" then
      parts[#parts + 1] = tostring(k) .. "=" .. tostring(v)
    end
  end
  table.sort(parts)
  local layers = {}
  for k, v in pairs((mask and mask.layers) or {}) do
    if v then
      layers[#layers + 1] = tostring(k)
    end
  end
  table.sort(layers)
  return table.concat(parts, ",") .. "|layers=" .. table.concat(layers, ",")
end

local DEFAULT_MASK_KEY = mask_key(SPIDER_PATH_MASK)

local function shared_key(entity, goal, opts)
  local mask = opts.collision_mask == SPIDER_PATH_MASK and DEFAULT_MASK_KEY
    or mask_key(opts.collision_mask)
  return table.concat({entity.surface.index, entity.force.index, entity.name,
    goal.x, goal.y, mask}, "|")
end

local function expired(group, now)
  if group.waypoints then
    return now - group.ready_at > SHARE_TTL
  end
  return not group.leader.valid or now - group.since > SHARE_PENDING_TIMEOUT
end

local function shared_route(key)
  local groups = shared_map()
  local s = lib_storage()
  local now = game.tick
  if not s.next_prune or now >= s.next_prune then
    s.next_prune = now + SHARE_PRUNE_INTERVAL
    for k, group in pairs(groups) do
      if expired(group, now) then groups[k] = nil end
    end
  end
  local group = groups[key]
  if group and expired(group, now) then
    groups[key] = nil
    return nil
  end
  return group
end

local function release_shared_owner(nav)
  if nav.share_owner and shared_map()[nav.share_key] == nav.share_owner then
    shared_map()[nav.share_key] = nil
  end
  nav.share_owner = nil
end

--- Resolve a finished path request id to its owner ({tag, purpose}).
--- Consumers call this from on_script_path_request_finished to find their
--- record; nil means the request wasn't made by this lib. Also un-tracks
--- the id, so stale completions die here.
---@param request_id number
---@return table?  {tag = opts.request_tag or entity.unit_number, purpose = string}
function Pathing.take_request(request_id)
  local s = storage.lib_pathing
  local reqs = s and s.requests
  if not reqs then
    return nil
  end
  local info = reqs[request_id]
  reqs[request_id] = nil
  return info
end

local function track_request(request_id, tag, purpose)
  request_map()[request_id] = {tag = tag, purpose = purpose}
end

--- request_path rejections rate-limit to one line per unique reason per
--- FAIL_LOG_INTERVAL: the large_entity incident flooded factorio-current.log
--- at ~2/s forever. Runtime-only diagnostics, stays out of storage.
local fail_log_at = {}
--- API-failure health lives in storage keyed by unit_number: storage is
--- the only deterministic state (save/load and MP joining clients share
--- it) — a module local would let a joining client disagree on whether
--- to call request_path and desync. Per-entity, not global: consumers
--- pass their own collision_mask, so a throw can be one caller's bad
--- args — a global window would let one bad record starve the fleet.
--- No nav lifecycle (order_move rebuild, reset, cancel) can wipe it.
local function api_fail_map()
  local s = lib_storage()
  s.api_fail = s.api_fail or {}
  return s.api_fail
end
local function log_request_failure(err)
  local reason = tostring(err)
  local now = game.tick
  local e = fail_log_at[reason]
  if e and (now - e.at) < FAIL_LOG_INTERVAL then
    e.n = e.n + 1
    return
  end
  local suffix = (e and e.n > 0) and (" x" .. e.n .. " suppressed") or ""
  fail_log_at[reason] = {at = now, n = 0}
  log("lib-spidertron-pathing: request_path failed: " .. reason .. suffix)
end

--- Issue an async path request for the entity's current nav.goal and track
--- it. Any previous pending request is un-tracked first so at most one
--- request per record is live: stale completions then die inside
--- Pathing.take_request. An API rejection rate-limits its log line and
--- cools down re-requests (REQUEST_FAIL_COOLDOWN); vanilla autopilot is
--- already walking to nav.goal. Returns "issued" when a request is in
--- flight, "rejected" when the API threw, "cooldown" when suppressed by
--- REQUEST_FAIL_COOLDOWN, and nil when skipped for deterministic reasons
--- (no goal, short hop, same-goal dedupe) — callers use it so retry
--- budgets count real attempts, not suppressed re-asks.
local function request_path(rec, target)
  local nav = rec.nav
  local entity = rec.entity
  if not (nav and nav.goal and entity and entity.valid) then
    return
  end
  target = target or nav.goal
  local opts = nav.opts or {}
  local min_dist_sq = opts.min_path_dist_sq or MIN_PATH_DIST_SQ
  --- Short hops gain nothing from pathfinding; keep the request budget for
  --- the long water/cliff detours that actually need it.
  if Util.distance_sq(entity.position, target) < min_dist_sq then
    return
  end
  --- Combat orbit/evade updates shift the goal a few tiles every 20 ticks;
  --- don't churn the pathfinder for them. When the goal barely moved and a
  --- request is already in flight, keep waiting for it — orphaning it and
  --- refusing to re-request left spiders standing forever.
  if nav.path_goal and Util.distance_sq(nav.path_goal, target) < min_dist_sq then
    return
  end
  --- An API rejection won't fix itself next tick: callers re-ask on their
  --- own cadence (consumer re-orders, stall watchdog) and each failure
  --- would log again. Cool down; straight-line autopilot keeps walking.
  local failed_at = api_fail_map()[entity.unit_number]
  if failed_at and (game.tick - failed_at) < REQUEST_FAIL_COOLDOWN then
    if nav.share_owner then
      release_shared_owner(nav)
    end
    return "cooldown"
  end
  if nav.request_id then
    Pathing.take_request(nav.request_id)
    nav.request_id = nil
  end
  local start, bounding_box, mask = path_origin(rec)
  local ok, request_id = pcall(function()
    return entity.surface.request_path {
      bounding_box = bounding_box,
      collision_mask = mask,
      start = start,
      goal = target,
      force = entity.force,
      --- Without this the requester's own box blocks the start position:
      --- every path comes back empty.
      entity_to_ignore = entity,
    }
  end)
  if ok and request_id then
    nav.request_id = request_id
    nav.request_since = game.tick
    api_fail_map()[entity.unit_number] = nil
    --- Dedupe marker rides only on an issued request: a rejected call
    --- leaves path_goal nil so post-cooldown re-asks aren't blocked by
    --- a request that never existed.
    nav.path_goal = {x = target.x, y = target.y}
    track_request(request_id, opts.request_tag or entity.unit_number, nav.purpose or "command")
    if nav.share_owner then nav.share_owner.since = game.tick end
    return "issued"
  elseif not ok then
    local fails = api_fail_map()
    fails[entity.unit_number] = game.tick
    --- Rejections are rare; prune stale entries while we're here so the
    --- map doesn't accumulate dead unit_numbers forever.
    for unit, at in pairs(fails) do
      if game.tick - at >= REQUEST_FAIL_COOLDOWN then
        fails[unit] = nil
      end
    end
    if nav.share_owner then
      release_shared_owner(nav)
    end
    log_request_failure(request_id)
    return "rejected"
  elseif nav.share_owner then
    release_shared_owner(nav)
  end
end

--- Advance nav.wp_index past every waypoint the entity has effectively
--- reached (bounded ~3 tiles, so it can't skip across water).
local function sync_wp_index(entity, nav)
  local wps = nav.waypoints
  if not (wps and nav.wp_index) then
    return
  end
  local pos = entity.position
  while nav.wp_index <= #wps
    and Util.distance_sq(wps[nav.wp_index], pos) <= WAYPOINT_REACH_SQ do
    nav.wp_index = nav.wp_index + 1
  end
end

--- Point the autopilot at wps[wp_index]; queue the remainder behind it when
--- add_autopilot_destination is available (2.1), else the queue is fed one
--- node at a time from on_command_completed.
local function feed_waypoints(entity, nav)
  local wps = nav.waypoints
  local idx = nav.wp_index
  if not (wps and idx and wps[idx]) then
    return
  end
  local ok = set_autopilot(entity, nav, wps[idx])
  if not ok then
    return
  end
  if nav.use_queue ~= false then
    for i = idx + 1, #wps do
      local added, err = pcall(function()
        entity.add_autopilot_destination(wps[i])
      end)
      if not added then
        log("lib-spidertron-pathing: add_autopilot_destination failed: " .. tostring(err))
        nav.use_queue = false --- API unavailable: fall back to manual stepping
        break
      end
    end
  end
end

--- Install a route and clear all share bookkeeping.
local function apply_waypoints(rec, wps)
  local nav = rec.nav
  local entity = rec.entity
  nav.waypoints = wps
  nav.wp_index = 1
  nav.stall_since = nil
  nav.retry_count = 0
  nav.origin_idx = 0
  nav.busy_retries = nil
  nav.path_goal = nil
  nav.share_key = nil
  nav.share_owner = nil
  nav.share_wait = nil
  nav.share_join = nil
  sync_wp_index(entity, nav)
  if nav.wp_index <= #wps then
    feed_waypoints(entity, nav)
  end
end

--- Extend the private connector without modifying the cached route.
local function merge_shared_route(wps, group, join_index, target)
  if #wps == 0 or Util.distance_sq(wps[#wps], target) > 0.25 then
    wps[#wps + 1] = {x = target.x, y = target.y}
  end
  local route = group.waypoints
  for i = join_index + 1, #route do
    wps[#wps + 1] = {x = route[i].x, y = route[i].y}
  end
  return wps
end

--- Join a completed shared route at the closest route waypoint to this
--- entity's position (ties resolve to the node further downstream, less route
--- left to walk), and only accept candidates within SHARE_JOIN_RADIUS. A
--- short hop to the meeting point skips pathfinding; otherwise request a
--- path only to the meeting point and merge the rest of the canonical route
--- on completion. Returns false when the caller should issue its own full
--- path request.
local function join_shared_route(rec, group, key)
  local nav = rec.nav
  local entity = rec.entity
  local wps = group.waypoints
  if not (wps and #wps > 0 and nav.goal) then
    return false
  end
  local pos = entity.position
  local best_i, best_sq = nil, math.min(SHARE_JOIN_RADIUS ^ 2,
    Util.distance_sq(pos, nav.goal) / 4)
  --- Prefer a later waypoint on ties. A connector longer than half the
  --- direct trip saves little search work. Never path to the final node twice.
  for i = 1, #wps - 1 do
    local d = Util.distance_sq(pos, wps[i])
    if d <= best_sq then
      best_i, best_sq = i, d
    end
  end
  if not best_i then return false end
  local target = wps[best_i]
  local opts = nav.opts or {}
  local min_dist_sq = opts.min_path_dist_sq or MIN_PATH_DIST_SQ
  if Util.distance_sq(pos, target) < min_dist_sq then
    local merged = merge_shared_route({}, group, best_i, target)
    apply_waypoints(rec, merged)
    return true
  end
  nav.share_key = key
  nav.share_wait = nil
  nav.share_join = {group = group, index = best_i, target = {x = target.x, y = target.y}}
  nav.path_goal = nil
  if request_path(rec, target) == "issued" and nav.request_id then
    return true
  end
  nav.share_join = nil
  nav.share_key = nil
  return false
end

--- A failed connector says nothing about reachability of the actual goal.
local function fallback_own_path(rec)
  local nav = rec.nav
  local entity = rec.entity
  nav.share_key = nil
  nav.share_owner = nil
  nav.share_wait = nil
  nav.share_join = nil
  nav.path_goal = nil
  nav.busy_retries = nil
  local outcome = request_path(rec)
  if outcome == "issued" and nav.request_id then
    set_autopilot(entity, nav, nil)
  else
    set_autopilot(entity, nav, nav.goal)
  end
end

--- Order an entity to `goal`. Must:
---  - set rec.nav = {goal=goal, request_id=?, waypoints=nil, wp_index=?,
---    stall_since=?, repath_count=0, opts=resolved}
---  - clear stale orders while waiting for a route or connector
---  - fire surface.request_path (bounding_box from entity prototype,
---    collision mask appropriate for spider-vehicle: blocks on `player`-layer
---    tiles — water/lava/oceans — and steps over every entity, cliffs
---    included); register via track_request so take_request can resolve it
---  - if request_path errors (pcall), leave vanilla autopilot to handle it
---@param rec table    {entity=LuaEntity, nav=lib-owned table}
---@param goal MapPosition
---@param opts table|string?  {purpose=string, collision_mask=table
---       (default SPIDER_PATH_MASK), snap_to_land=bool (default true),
---       min_path_dist_sq=n, share_path=bool (default true: share one path
---       request with other spiders heading to the same destination),
---       request_tag=any (default unit_number),
---       speed_fn=fun(entity)->n, stop_fn=fun(entity)};
---       a bare string is treated as {purpose = string}
function Pathing.order_move(rec, goal, opts)
  local entity = rec.entity
  if not (entity and entity.valid and goal) then
    return
  end
  local o = resolve_opts(opts)
  goal = copy_position(goal)
  --- A goal sitting on water is unreachable: snap it to the nearest shore
  --- (patrol/engage points, stray remote clicks) instead of stalling.
  local snapped = o.snap_to_land and snap_goal(entity, goal) or goal
  --- A same-goal re-order keeps its in-flight request: orphaning it and
  --- re-issuing on every cadence tick churns the pathfinder (the dedupe
  --- marker dies with the rebuilt nav). A genuinely different goal
  --- orphans the stale request as before.
  local old_nav = rec.nav
  local min_dist_sq = o.min_path_dist_sq or MIN_PATH_DIST_SQ
  local carry = old_nav and old_nav.request_id
    and Util.distance_sq(snapped, old_nav.goal) < min_dist_sq
  local long_hop = Util.distance_sq(entity.position, snapped) >= min_dist_sq
  local new_key = o.share_path and long_hop and shared_key(entity, snapped, o) or nil
  if old_nav and old_nav.share_key and old_nav.share_key ~= new_key then
    release_shared_owner(old_nav)
    carry = false
  end
  if old_nav and old_nav.request_id and not carry then
    Pathing.take_request(old_nav.request_id)
  end
  rec.nav = {
    goal = {x = snapped.x, y = snapped.y},
    request_id = carry and old_nav.request_id,
    request_since = carry and old_nav.request_since,
    path_goal = carry and old_nav.path_goal,
    waypoints = nil,
    wp_index = nil,
    stall_since = nil,
    repath_count = 0,
    retry_count = 0,
    use_queue = nil,
    purpose = o.purpose,
    opts = o,
  }
  local nav = rec.nav
  if carry then
    nav.busy_retries = old_nav.busy_retries
    nav.retry_count = old_nav.retry_count
    nav.origin_idx = old_nav.origin_idx
    nav.share_key = old_nav.share_key
    nav.share_owner = old_nav.share_owner
    nav.share_join = old_nav.share_join
  end
  set_autopilot(entity, nav, nil)
  if carry then return end
  if goal_blacklisted(entity, snapped) then
    release_shared_owner(nav)
    nav.failed = true
    pcall(function()
      stop_entity(entity, nav.opts)
    end)
    return
  end
  if new_key then
    local group = shared_route(new_key)
    if not group then
      group = {since = game.tick, leader = entity}
      shared_map()[new_key] = group
      nav.share_key = new_key
      nav.share_owner = group
    elseif not group.waypoints then
      nav.share_key = new_key
      nav.share_wait = true
      return
    elseif join_shared_route(rec, group, new_key) then
      return
    end
  end
  request_path(rec)
  if nav.share_owner and not nav.request_id then
    release_shared_owner(nav)
  end
  --- No request fired: short hop, or the API rejected the call — straight
  --- line is the only option left.
  if not nav.request_id then
    set_autopilot(entity, nav, snapped)
  end
end

--- Terminal give-up once the request/repath budget is spent: park the
--- entity and flag the nav failed. Straight-lining the autopilot at an
--- unreachable goal just presses the spider against water or cliffs
--- forever — the consumer sees nav.failed and decides what to do next.
local function give_up(entity, nav)
  set_autopilot(entity, nav, nil)
  pcall(function()
    stop_entity(entity, nav.opts)
  end)
  nav.failed = true
end

--- Feed a finished path to the owning record: convert path nodes into
--- autopilot waypoints (entity.add_autopilot_destination if available in
--- 2.1, else sequence autopilot_destination as nodes are reached). Call it
--- from the consumer's on_script_path_request_finished handler after
--- Pathing.take_request resolves the record; pass the raw event — staleness
--- (a superseded leg's request id) is resolved internally.
---@param rec table
---@param event table  on_script_path_request_finished event
---       (event.path may be nil on failure, event.try_again_later, event.id)
function Pathing.on_path_finished(rec, event)
  local nav = rec.nav
  if not nav then
    return
  end
  if event.id and nav.request_id ~= event.id then
    return --- stale: a newer request owns this route
  end
  nav.request_id = nil
  local entity = rec.entity
  if not (entity and entity.valid and nav.goal) then
    return
  end
  --- Abort-on-external-control: someone else wrote autopilot_destination
  --- while the request was in flight (player click, another mod). The
  --- spider is theirs now — drop the route instead of stomping it. A nil
  --- destination means nobody is driving, so the path still applies.
  local ok_ext, cur_dest = pcall(function()
    return entity.autopilot_destination
  end)
  if ok_ext and cur_dest then
    local ours = same_pos(cur_dest, nav.dest_set) or same_pos(cur_dest, nav.goal)
    if not ours and nav.waypoints then
      for i = nav.wp_index or 1, #nav.waypoints do
        if same_pos(cur_dest, nav.waypoints[i]) then
          ours = true
          break
        end
      end
    end
    if not ours then
      Pathing.reset(rec)
      return
    end
  end
  local path = event.path

  if event.try_again_later then
    --- Pathfinder is busy, not failed — with many spiders queuing requests
    --- this is the common case. Keep re-asking on a separate budget;
    --- treating it as a failure was pushing every spider to vanilla
    --- straight-lines over water.
    nav.busy_retries = (nav.busy_retries or 0) + 1
    local join = nav.share_join
    if nav.busy_retries <= 10 then
      nav.path_goal = nil
      if request_path(rec, join and join.target) ~= "issued" and join then
        fallback_own_path(rec)
      end
    elseif join then
      nav.retry_count = 0
      fallback_own_path(rec)
    else
      release_shared_owner(nav)
      nav.failed = true
    end
    return
  end
  --- A leg-origin request runs with an empty collision mask, so its "path"
  --- can be a straight line across water or lava. Any node sitting on a
  --- `player`-layer blocked tile is unwalkable for the torso — count the
  --- whole route as no path and let the retry/fail flow below run.
  local path_blocked = false
  if path then
    for _, node in pairs(path) do
      if node.position and Util.is_blocked(entity.surface, node.position) then
        path_blocked = true
        break
      end
    end
  end
  if not path or #path == 0 or path_blocked then
    if nav.share_join then
      fallback_own_path(rec)
      return
    end
    --- Rate-limited diagnostic: position+surface pinpoints the failing
    --- area without flooding the log at ~5/sec.
    if game.tick % 600 == 0 then
      log("lib-spidertron-pathing: path empty on " .. entity.surface.name .. " goal=" .. math.floor(nav.goal.x) .. "," .. math.floor(nav.goal.y))
    end
    --- Torso origin failed: retry from the next odd leg — legs straddle
    --- obstacles that wedge the body. Only when every leg has failed does
    --- the retry budget advance a full round through all origins.
    local can_retry = next_leg_origin(entity, nav)
    if not can_retry then
      nav.origin_idx = 0
      nav.retry_count = (nav.retry_count or 0) + 1
      can_retry = nav.retry_count <= MAX_RETRIES
    end
    if can_retry then
      nav.path_goal = nil --- retry must bypass the same-goal dedupe
      request_path(rec)
    else
      --- No passable route exists. Blacklist the goal so the next spider
      --- doesn't burn a request on it, then park — the consumer sees
      --- nav.failed and decides what to do next.
      blacklist_map()[goal_key(entity.surface.index, nav.goal)] = game.tick
      release_shared_owner(nav)
      give_up(entity, nav)
    end
    return
  end

  --- Thin to >=MIN_NODE_GAP between queued nodes: the pathfinder returns
  --- nodes ~1.4 tiles apart and the autopilot orbits each one — a fast
  --- spider visibly loops around every micro-destination (verified live:
  --- one spider carried a 103-node queue). Keep every ~10th tile and
  --- always the final node.
  local MIN_NODE_GAP_SQ = 100
  local wps = {}
  local last = entity.position
  local raw = {}
  for _, node in pairs(path) do
    if node.position then
      raw[#raw + 1] = {x = node.position.x, y = node.position.y}
    end
  end
  for i, node in ipairs(raw) do
    if i == #raw or Util.distance_sq(last, node) >= MIN_NODE_GAP_SQ then
      wps[#wps + 1] = node
      last = node
    end
  end
  if #wps == 0 then
    local join = nav.share_join
    nav.retry_count = (nav.retry_count or 0) + 1
    if nav.retry_count <= MAX_RETRIES then
      nav.path_goal = nil
      if request_path(rec, join and join.target) ~= "issued" and join then
        fallback_own_path(rec)
      end
    elseif join then
      nav.retry_count = 0
      fallback_own_path(rec)
    else
      release_shared_owner(nav)
      nav.failed = true
    end
    return
  end
  if nav.share_join then
    local join = nav.share_join
    local group = shared_route(nav.share_key)
    if group ~= join.group then
      nav.retry_count = 0
      fallback_own_path(rec)
      return
    end
    wps = merge_shared_route(wps, group, join.index, join.target)
    apply_waypoints(rec, wps)
    return
  end
  --- The pathfinder only gets within `radius` of the goal; append the exact
  --- goal so the final leg doesn't stop short.
  if Util.distance_sq(wps[#wps], nav.goal) > WAYPOINT_REACH_SQ then
    wps[#wps + 1] = {x = nav.goal.x, y = nav.goal.y}
  end
  local group = nav.share_owner
  if group then
    group.leader = nil
    group.ready_at = game.tick
    group.waypoints = {}
    for i, wp in ipairs(wps) do
      group.waypoints[i] = {x = wp.x, y = wp.y}
    end
  end
  apply_waypoints(rec, wps)
end

--- Per-call-site stall watchdog. If speed ~0 while far from goal for
--- N ticks, bump waypoint or re-request path (max ~3 repaths, then give up
--- and let vanilla autopilot grind). Must be cheap: runs every ~20 ticks
--- per entity.
function Pathing.tick(rec)
  local nav = rec.nav
  if not (nav and nav.goal) then
    return
  end
  local entity = rec.entity
  if not (entity and entity.valid) then
    return
  end

  if nav.share_wait or nav.share_join then
    if Pathing.externally_driven(rec) then
      Pathing.reset(rec)
      return
    end
  end
  if nav.share_wait then
    local group = shared_route(nav.share_key)
    if not group or group.waypoints then
      --- Re-enter normal selection so only the first orphan becomes owner.
      Pathing.order_move(rec, nav.goal, nav.opts)
    end
    return
  end

  --- A path request is in flight: standing still is expected, not a stall —
  --- unless the request is older than the timeout, in which case it is lost
  --- (event never resolves) and we fall through to repath/fail handling.
  if nav.request_id then
    if (game.tick - (nav.request_since or 0)) <= REQUEST_TIMEOUT then
      --- Waiting on the pathfinder: restart the position window so a
      --- just-applied route isn't repathed before it can move.
      nav.stuck_pos = {x = entity.position.x, y = entity.position.y}
      nav.stuck_tick = game.tick
      return
    end
    Pathing.take_request(nav.request_id)
    nav.request_id = nil
    nav.path_goal = nil
    if nav.share_join then
      nav.retry_count = 0
      fallback_own_path(rec)
      return
    end
    if nav.share_owner then
      release_shared_owner(nav)
    end
  end

  --- Position watchdog: the speed-based stall checks below miss a spider
  --- shuffling in place or creeping just over STALL_SPEED — if it covered
  --- less than ~1.5 tiles in ~180 ticks with a goal pending, drop whatever
  --- the autopilot is doing and re-request the path.
  local now = game.tick
  if nav.stuck_pos and (now - (nav.stuck_tick or now)) >= STUCK_TICKS then
    local moved = Util.distance_sq(entity.position, nav.stuck_pos)
    nav.stuck_pos = {x = entity.position.x, y = entity.position.y}
    nav.stuck_tick = now
    if moved < STUCK_DIST_SQ and not nav.failed and not Pathing.arrived(rec) then
      nav.origin_idx = 0
      nav.path_goal = nil
      --- Same outcome accounting as the stall path: anything but a
      --- cooldown suppression spends one shared repath unit. Rejections
      --- prove the API is dead; issued-but-lost requests and
      --- deterministic skips are also failed interventions — any of
      --- them looping free here (the stall path below early-returns
      --- while the spider creeps over STALL_SPEED) never terminates.
      if request_path(rec) ~= "cooldown" then
        nav.repath_count = (nav.repath_count or 0) + 1
        if nav.repath_count > MAX_REPATHS then
          release_shared_owner(nav)
          give_up(entity, nav)
          return
        end
        if nav.request_id then
          --- A request is in flight: drop whatever the autopilot was
          --- doing and wait for the refined route.
          set_autopilot(entity, nav, nil)
        end
        --- This counted outcome was the tick's one budget spend —
        --- falling through would let the stall path charge it again.
        return
      end
      --- "cooldown": suppressed, no spend — keep the straight-line
      --- autopilot and fall through to settle/stall handling.
    end
  elseif not nav.stuck_pos then
    nav.stuck_pos = {x = entity.position.x, y = entity.position.y}
    nav.stuck_tick = now
  end

  --- Last-meter settle: the engine drops the autopilot destination at its
  --- own reach tolerance, so a fast spider coasts past the goal. Once the
  --- route is consumed (or a straight-line order), re-assert the goal
  --- every time the destination lapses or the spider stops short — each
  --- assert is a real brake-and-settle approach like the player clicking
  --- again, not a mid-flight pass-through. Bounded; beyond it the stall
  --- watchdog repaths as before.
  local route_done = not nav.waypoints or (nav.wp_index or 1) > #nav.waypoints
  if route_done and nav.goal and not nav.failed and not Pathing.arrived(rec) then
    local dest = entity.autopilot_destination
    if (not dest or Util.distance_sq(dest, nav.goal) > 4)
      and (nav.settle_count or 0) < 6 then
      nav.settle_count = (nav.settle_count or 0) + 1
      set_autopilot(entity, nav, nav.goal)
      return
    end
  end

  local speed = entity_speed(entity, nav.opts)
  if speed > STALL_SPEED then
    nav.stall_since = nil
    return
  end
  if Util.distance_sq(entity.position, nav.goal) <= STALL_GOAL_DIST_SQ then
    nav.stall_since = nil
    return
  end

  nav.stall_since = nav.stall_since or now
  if now - nav.stall_since < STALL_TICKS then
    return
  end
  nav.stall_since = now

  --- Stalled: first try skipping the waypoint it's stuck on.
  if nav.waypoints and nav.wp_index then
    sync_wp_index(entity, nav)
    if nav.wp_index < #nav.waypoints then
      nav.wp_index = nav.wp_index + 1
      feed_waypoints(entity, nav)
      return
    end
  end

  --- Out of waypoints (or none yet): re-request the path a few times, then
  --- give up — never straight-line the goal. Dead records stop here: a
  --- failed nav never spends another API call.
  if nav.failed then
    return
  end
  nav.retry_count = 0
  nav.origin_idx = 0
  nav.path_goal = nil --- re-request must bypass the same-goal dedupe
  --- Outcome-based like the position watchdog: the call is classified
  --- first, then the budget spends on real outcomes only — issue,
  --- rejection, deterministic skip. A cooldown-suppressed call is no
  --- attempt, and give-up can only be triggered by an outcome, never by
  --- the counter crossing MAX on a suppressed or unmade call.
  if request_path(rec) ~= "cooldown" then
    nav.repath_count = (nav.repath_count or 0) + 1
    if nav.repath_count > MAX_REPATHS then
      release_shared_owner(nav)
      give_up(entity, nav)
    end
  end
end

--- True when the entity's current autopilot destination wasn't issued by us
--- (a vanilla waypoint queue, another mod). Consumers gate auto-orders on
--- this so player-set routes are never stomped; it clears when the queue
--- drains (autopilot_destination goes nil) and control resumes.
local EXTERNAL_GRACE = 3600 --- a foreign route older than ~60s is released

function Pathing.externally_driven(rec)
  local entity = rec.entity
  if not (entity and entity.valid) then
    return false
  end
  local nav = rec.nav or {}

  --- Vanilla patrol loops and queued waypoint chains are never claimed —
  --- they refresh forever and belong to whoever set them.
  local ok, sticky = pcall(function()
    local queued = entity.autopilot_destinations
    return (entity.autopilot_patrol_size or 0) > 0 or (queued and #queued > 1)
  end)
  if ok and sticky then
    return true
  end

  local ok2, dest = pcall(function()
    return entity.autopilot_destination
  end)
  if not ok2 or not dest then
    nav.ext_since = nil
    return false --- nothing driving it
  end
  local external
  if not nav.goal then
    external = true --- destination exists but we never ordered one
  elseif nav.waypoints then
    external = true
    for i = nav.wp_index or 1, #nav.waypoints do
      if same_pos(nav.waypoints[i], dest) then
        external = false --- walking one of our refined nodes
        break
      end
    end
  else
    external = not same_pos(nav.goal, dest)
  end
  if not external then
    nav.ext_since = nil
    return false
  end
  --- Grace release: a stale destination held for a while lets the consumer
  --- take over (order_move clears it anyway). Live user routes keep
  --- changing their destination, which resets the clock implicitly.
  nav.ext_since = nav.ext_since or game.tick
  return (game.tick - nav.ext_since) <= EXTERNAL_GRACE
end

--- True when the entity is within ~4 tiles of nav.goal and ~stopped.
function Pathing.arrived(rec)
  local nav = rec.nav
  if not (nav and nav.goal) then
    return false
  end
  local entity = rec.entity
  if not (entity and entity.valid) then
    return false
  end
  if Util.distance_sq(entity.position, nav.goal) > ARRIVE_DIST_SQ then
    return false
  end
  return entity_speed(entity, nav.opts) <= STALL_SPEED
end

--- Call on defines.events.on_spider_command_completed (entity reached its
--- current autopilot destination). Advance to the next queued waypoint or
--- mark arrival; consumers notice arrival via Pathing.arrived.
function Pathing.on_command_completed(rec)
  local nav = rec.nav
  if not (nav and nav.goal) then
    return
  end
  local entity = rec.entity
  if not (entity and entity.valid) then
    return
  end
  nav.stall_since = nil
  if not (nav.waypoints and nav.wp_index) then
    return
  end
  sync_wp_index(entity, nav)
  if nav.wp_index > #nav.waypoints then
    --- The engine drops the last destination the moment its reach
    --- tolerance hits, so a fast spider coasts past the goal with nothing
    --- pulling it back. Re-assert the goal (bounded) so the autopilot does
    --- a fresh brake-and-settle onto it — same as the player clicking the
    --- destination again. Skipped once actually arrived/stopped.
    if (nav.settle_count or 0) < 3 and not Pathing.arrived(rec) then
      nav.settle_count = (nav.settle_count or 0) + 1
      set_autopilot(entity, nav, nav.goal)
    end
    return
  end
  --- With queue feeding the engine is already targeting this node; only push
  --- it ourselves when nothing matching is queued (manual-stepping fallback).
  local ok, queued = pcall(function()
    return entity.autopilot_destinations
  end)
  if ok and queued then
    for _, q in pairs(queued) do
      if Util.distance_sq(q, nav.waypoints[nav.wp_index]) <= 4 then
        return
      end
    end
  end
  feed_waypoints(entity, nav)
end

--- Append a player-clicked waypoint to the end of the current route
--- (shift+click). Vanilla already queued the node on the autopilot, so the
--- entity walks the existing path then continues to the click — we only
--- extend the nav bookkeeping so arrival/stall logic treats it as part of
--- this route.
function Pathing.append_goal(rec, position)
  local nav = rec.nav
  if not nav then
    return
  end
  position = copy_position(position)
  if nav.share_owner then
    release_shared_owner(nav)
  end
  if nav.share_join and nav.request_id then
    Pathing.take_request(nav.request_id)
    nav.request_id = nil
    nav.path_goal = nil
  end
  nav.share_key = nil
  nav.share_wait = nil
  nav.share_join = nil
  nav.waypoints = nav.waypoints or {}
  nav.waypoints[#nav.waypoints + 1] = position
  nav.goal = position
  nav.failed = nil
  nav.settle_count = nil --- extended route gets its own settle budget
end

--- Drop route bookkeeping without touching the entity: un-tracks any
--- in-flight path request and wipes nav. Use instead of bare `nav = {}` so
--- stale request completions can't corrupt a newer route.
function Pathing.reset(rec)
  local nav = rec.nav
  if nav then
    if nav.share_owner then
      release_shared_owner(nav)
    end
    if nav.request_id then
      Pathing.take_request(nav.request_id)
    end
  end
  rec.nav = {}
end

--- Cancel any pending route (clears autopilot_destination too).
function Pathing.cancel(rec)
  if not rec then
    return
  end
  local nav = rec.nav
  if nav then
    if nav.share_owner then
      release_shared_owner(nav)
    end
    if nav.request_id then
      Pathing.take_request(nav.request_id)
    end
  end
  local entity = rec.entity
  if entity and entity.valid then
    set_autopilot(entity, nav, nil)
    pcall(function()
      stop_entity(entity, nav and nav.opts)
    end)
  end
  rec.nav = {}
end

return Pathing
