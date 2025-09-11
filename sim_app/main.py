# sim_app/main.py
import asyncio
import json
import math
import os
import signal
import sys

from sim_app.sim_client import get_sim
from sim_app import shared
from sim_app.check_nearest_robot import excute
from sim_app.robot_controller import OmniRobotController
#from sim_app.path_viz import live_plotter

ROBOT_IDS = ["Rob0", "Rob1", "Rob2"]
ID_TO_MODEL = {"Rob0": "Omnirob0", "Rob1": "Omnirob1", "Rob2": "Omnirob2"}

GOAL_FILE = "shared_goal.json"
CMD_FILE = "shared_cmd.json"
REPLY_FILE = "shared_reply.json"

LOCATION_MAP = {
    "Meetings Table": (-1.500, -7.000),
    "Office Table": (-2.000, 2.000),
    "Cupboard A": (6.800, 1.000),
    "Cupboard B": (3.800, 1.000),
    "Cupboard C": (3.800, -3.000),
    "Cupboard D": (6.800, -3.000),
    "Meetings Rack": (-4.500, -4.000),
    "Office Rack": (-4.500, 0.000),
    "Rack A": (8.000, -5.000),
    "Rack B": (5.000, -5.000),
    "Rack C": (8.000, -9.000),
    "Rack D": (5.000, -9.000),
    "Rack 1": (3.000, -2.000),
    "Rack 2": (3.000, -6.000),
    "Rack 3": (3.000, -10.000),
    "test": (7.000, -0.700),
}

# Global shutdown flag
shutdown_event = asyncio.Event()

async def init_all_controllers():
    ctrls, conns = {}, {}
    for rid, model in ID_TO_MODEL.items():
        client, sim = await get_sim()
        ctrl = OmniRobotController()
        await ctrl.init_handles(sim, robot_name=model)
        pos = await ctrl.get_position()
        if shared.robot_start_positions[rid] == (0.0, 0.0) or shared.robot_start_positions[rid] is None:
            shared.robot_start_positions[rid] = (pos[0], pos[1])
        shared.robot_positions[rid] = (pos[0], pos[1])
        ctrls[rid] = ctrl
        conns[rid] = (client, sim)
    return ctrls, conns

async def refresh_all_robot_states(ctrls):
    for rid, ctrl in ctrls.items():
        try:
            pos = await ctrl.get_position()
            ori = await ctrl.get_orientation()
            shared.robot_positions[rid] = (pos[0], pos[1])
            shared.robot_orientation[rid] = ori
        except Exception as e:
            print(f"⚠️ Failed refresh for {rid}: {e}")

def try_read_json(path):
    if not os.path.exists(path):
        return None
    try:
        with open(path, "r") as f:
            data = json.load(f)
        try:
            os.remove(path)
        except Exception:
            pass
        return data
    except Exception as e:
        print(f"⚠️ Failed to read {path}: {e}")
        return None

async def write_reply(obj):
    with open(REPLY_FILE, "w") as f:
        json.dump(obj, f)

async def handle_goal_file(conns, active_tasks):
    data = try_read_json(GOAL_FILE)
    if not data:
        return
    (key, goal) = list(data.items())[0]
    if key == "auto":
        candidates = []
        for rid in ROBOT_IDS:
            if shared.robot_status.get(rid) not in (None, "idle"):
                continue
            rx, ry = shared.robot_positions.get(rid, (0.0, 0.0))
            d = math.hypot(goal[0] - rx, goal[1] - ry)
            candidates.append((d, rid))
        if not candidates:
            print("⛔ No idle robots available for auto-dispatch.")
            return
        _, robot_name = min(candidates)
    else:
        robot_name = key

    shared.robot_goal[robot_name] = tuple(goal)
    shared.robot_status[robot_name] = "busy"
    print(f"✅ Goal set for {robot_name}: {goal}")

    if robot_name not in active_tasks:
        start_pos = shared.robot_positions.get(robot_name, (0.0, 0.0))
        start_ori = shared.robot_orientation.get(robot_name, (0.0, 0.0, 0.0))
        _client, sim_r = conns[robot_name]
        active_tasks[robot_name] = asyncio.create_task(
            excute(sim_r, start_pos, start_ori, robot_name, goal)
        )

async def handle_cmd_file(conns, controllers, active_tasks):
    cmd = try_read_json(CMD_FILE)
    if not cmd:
        return

    ctype = cmd.get("type")
    rid = cmd.get("robot_id")

    if ctype == "status":
        if rid:
            out = {rid: {"status": shared.robot_status.get(rid),
                         "goal": shared.robot_goal.get(rid)}}
        else:
            out = {r: {"status": shared.robot_status.get(r),
                       "goal": shared.robot_goal.get(r)} for r in ROBOT_IDS}
        await write_reply(out)

    elif ctype == "position":
        if rid:
            out = {rid: {"position": shared.robot_positions.get(rid, (0.0, 0.0))}}
        else:
            out = {r: {"position": shared.robot_positions.get(r, (0.0, 0.0))} for r in ROBOT_IDS}
        await write_reply(out)

    elif ctype == "stop" and rid in ROBOT_IDS:
        shared.robot_abort[rid] = True
        await write_reply({rid: "stopping"})

    elif ctype == "stop_all":
        for r in ROBOT_IDS:
            shared.robot_abort[r] = True
        shutdown_event.set()
        await write_reply({"status": "stopping_all"})

    elif ctype == "go_home" and rid in ROBOT_IDS:
        home = shared.robot_start_positions.get(rid) or shared.robot_positions.get(rid)
        shared.robot_abort[rid] = True
        shared.pending_home[rid] = tuple(home)
        await write_reply({rid: {"queued_home_to": home}})

    elif ctype == "nearest_to_location":
        label = cmd.get("location_label")
        if label not in LOCATION_MAP:
            await write_reply({"error": f"unknown location '{label}'"})
            return
        lx, ly = LOCATION_MAP[label]
        best = None
        for r in ROBOT_IDS:
            px, py = shared.robot_positions.get(r, (0.0, 0.0))
            d = math.hypot(lx - px, ly - py)
            if (best is None) or (d < best[0]):
                best = (d, r)
        await write_reply({"label": label, "robot": best[1], "distance": best[0]})

async def run():
    # Install SIGINT handler only when a loop exists (Unix). On Windows we use KeyboardInterrupt.
    try:
        loop = asyncio.get_running_loop()
        loop.add_signal_handler(signal.SIGINT, shutdown_event.set)
    except (NotImplementedError, RuntimeError):
        pass

    if os.path.exists(REPLY_FILE):
        try:
            os.remove(REPLY_FILE)
        except Exception:
            pass

    shared.load_map()

    controllers, conns = await init_all_controllers()

    any_sim = next(iter(conns.values()))[1]
    await any_sim.startSimulation()
    print("✅ Connected & simulation started")

    # Track live plotter tasks so we can cancel them on exit
    #live_tasks = [asyncio.create_task(live_plotter(rid, period_s=0.5)) for rid in ROBOT_IDS]

    active_tasks = {}
    try:
        while not shutdown_event.is_set():
            await refresh_all_robot_states(controllers)
            await handle_goal_file(conns, active_tasks)
            await handle_cmd_file(conns, controllers, active_tasks)

            # reap finished robot tasks
            for rid, t in list(active_tasks.items()):
                if t.done():
                    try:
                        _ = t.result()
                    except Exception:
                        pass
                    shared.robot_status[rid] = "idle"
                    shared.robot_goal[rid] = None
                    del active_tasks[rid]

            # queue go_home if requested
            for rid in ROBOT_IDS:
                home = shared.pending_home.get(rid)
                if home and rid not in active_tasks and shared.robot_status.get(rid) == "idle":
                    shared.pending_home[rid] = None
                    shared.robot_goal[rid] = tuple(home)
                    shared.robot_status[rid] = "busy"
                    start_pos = shared.robot_positions.get(rid, (0.0, 0.0))
                    start_ori = shared.robot_orientation.get(rid, (0.0, 0.0, 0.0))
                    _client, sim_r = conns[rid]
                    active_tasks[rid] = asyncio.create_task(
                        excute(sim_r, start_pos, start_ori, rid, home)
                    )

            await asyncio.sleep(0.05)

    except KeyboardInterrupt:
        # Windows: Ctrl+C lands here
        print("🛑 Ctrl+C — shutting down…")
        shutdown_event.set()
        for r in ROBOT_IDS:
            shared.robot_abort[r] = True

    finally:
        # Cancel background tasks
        for t in list(active_tasks.values()):
            t.cancel()
        await asyncio.gather(*active_tasks.values(), return_exceptions=True)

        # for t in live_tasks:
        #     t.cancel()
        # await asyncio.gather(*live_tasks, return_exceptions=True)

        # Stop sim promptly
        try:
            await asyncio.wait_for(any_sim.stopSimulation(), timeout=2.0)
        except Exception:
            pass

        # Best-effort save
        try:
            if not shared.FREEZE_MAP:
                shared.save_map()
                print(f"💾 Map saved to: {shared.MAP_FILE}")
        except Exception as e:
            print(f"⚠️ Failed to save map on exit: {e}")

        # Close clients quickly
        for client, _ in conns.values():
            try:
                await asyncio.wait_for(client.__aexit__(None, None, None), timeout=1.5)
            except Exception:
                pass

if __name__ == "__main__":
    
    if sys.platform == "win32" and sys.version_info >= (3, 8):
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        # If Ctrl+C happens before loop starts, still exit cleanly
        raise SystemExit(130)
