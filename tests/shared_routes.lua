package.loaded["__lib-spidertron-pathing__.lib.util"] = require("lib.util")
local P = require("nav")
storage, game, log = {}, {tick = 1}, print
local requests, units = {}, 0
local function pos(x, y) return {x = x, y = y or 0} end
local goal = pos(200)
local function spider(x, y)
  units = units + 1
  local surface = {
    index = 1, name = "nauvis", get_tile = function() return nil end,
    request_path = function(args)
      requests[#requests + 1] = args
      return #requests
    end,
  }
  return {entity = {
    valid = true, unit_number = units, name = "spidertron", force = {index = 1},
    surface = surface, position = pos(x, y), prototype = {collision_box = {}},
    add_autopilot_destination = function() end, stop_spider = function() end,
  }}
end
local function finish(rec, nodes, busy)
  local id = rec.nav.request_id
  assert(P.take_request(id).tag == rec.entity.unit_number)
  local path = {}
  for i, point in ipairs(nodes) do path[i] = {position = point} end
  P.on_path_finished(rec, {id = id, path = path, try_again_later = busy})
end
local leader, near, side, far = spider(0), spider(21), spider(80, 32), spider(80, 90)
local player = spider(0)
for _, rec in ipairs({leader, near, side, far, player}) do P.order_move(rec, goal) end
assert(#requests == 1)
player.entity.autopilot_destination = pos(-30)
finish(leader, {pos(20), pos(80), pos(140, 20), goal})
P.tick(player)
assert(player.entity.autopilot_destination.x == -30 and not player.nav.goal)
P.tick(near)
assert(#requests == 1 and near.entity.autopilot_destination.x == 80)
P.append_goal(near, pos(300))
assert(#near.nav.waypoints == 5)
P.tick(side)
assert(#requests == 2 and requests[2].goal.x == 80)
finish(side, {}, true)
assert(requests[3].goal.x == 80)
finish(side, {pos(78, 16), pos(80)})
assert(#side.nav.waypoints == 4 and side.nav.waypoints[3].y == 20)
assert(side.nav.waypoints[4].x == 200)
P.tick(far)
assert(requests[4].goal.x == 200)
local failed = spider(80, 32)
P.order_move(failed, goal)
finish(failed, {})
assert(requests[failed.nav.request_id].goal.x == 200 and not failed.nav.failed)
local other = spider(20)
other.entity.force.index = 2
P.order_move(other, goal)
assert(other.nav.request_id)
local solo = spider(20)
P.order_move(solo, goal, {share_path = false})
assert(solo.nav.request_id)
local late = spider(80, 32)
P.order_move(late, goal)
game.tick = 1202
local fresh, a, b = spider(0), spider(1), spider(2)
for _, rec in ipairs({fresh, a, b}) do P.order_move(rec, goal) end
assert(fresh.nav.request_id and a.nav.share_wait and b.nav.share_wait)
P.cancel(fresh)
P.tick(a)
P.tick(b)
assert(a.nav.request_id and not b.nav.request_id)
finish(a, {pos(25), pos(90), goal})
finish(late, {pos(80)})
assert(requests[late.nav.request_id].goal.x == 200)
P.tick(b)
assert(requests[b.nav.request_id].goal.x == 25)
local stale = b.nav.request_id
P.order_move(b, pos(-300))
assert(not P.take_request(stale) and requests[b.nav.request_id].goal.x == -300)
local lost, takeover, waiting = spider(0), spider(1), spider(2)
for _, rec in ipairs({lost, takeover, waiting}) do P.order_move(rec, pos(500)) end
game.tick = game.tick + 421
P.tick(takeover)
P.tick(waiting)
assert(takeover.nav.request_id and waiting.nav.share_wait)
P.reset(lost)
finish(takeover, {pos(15), pos(200), pos(500)})
P.tick(waiting)
assert(waiting.entity.autopilot_destination.x == 15)
local timeout = spider(200, 30)
P.order_move(timeout, pos(500))
local connector = timeout.nav.request_id
assert(requests[connector].goal.x == 200)
game.tick = game.tick + 301
P.tick(timeout)
assert(not P.take_request(connector) and requests[timeout.nav.request_id].goal.x == 500)

local function squad(share)
  local start = #requests
  local members = {}
  for i = 1, 50 do
    members[i] = spider(0, i % 8)
    P.order_move(members[i], pos(1000), {share_path = share})
  end
  finish(members[1], {pos(10), pos(400), pos(1000)})
  for i = 2, #members do
    P.tick(members[i])
    if share then assert(members[i].nav.waypoints[3].x == 1000) end
  end
  return #requests - start
end
assert(squad(false) == 50)
assert(squad(true) == 1)
local dead, survivor = spider(0), spider(1)
P.order_move(dead, pos(700))
P.order_move(survivor, pos(700))
dead.entity.valid = false
P.tick(survivor)
assert(survivor.nav.request_id and not survivor.nav.share_wait)

storage = {}
game.tick = 100000
local array_goal = spider(0)
P.order_move(array_goal, {200, 0}, {share_path = false})
assert(array_goal.nav.goal.x == 200 and array_goal.nav.goal.y == 0)
P.append_goal(array_goal, {300, 10})
assert(array_goal.nav.goal.x == 300 and array_goal.nav.goal.y == 10)
local mutable = {x = 400, y = 20}
P.append_goal(array_goal, mutable)
mutable.x = 999
assert(array_goal.nav.goal.x == 400 and array_goal.nav.waypoints[#array_goal.nav.waypoints].x == 400)

local foreign = spider(0)
foreign.nav = {}
foreign.entity.autopilot_destination = pos(-30)
game.tick = 100001
assert(P.externally_driven(foreign))
game.tick = 103501
foreign.entity.autopilot_destination = pos(-40)
assert(P.externally_driven(foreign))
game.tick = 104200
assert(P.externally_driven(foreign))
game.tick = 107102
assert(not P.externally_driven(foreign))

storage = {}
game.tick = 120001
local diag = spider(0)
P.order_move(diag, pos(500), {share_path = false})
local logs = {}
local old_log = log
log = function(msg) logs[#logs + 1] = msg end
finish(diag, {})
log = old_log
assert(#logs == 1 and logs[1]:find("pos=", 1, true))

print("shared routes passed")
