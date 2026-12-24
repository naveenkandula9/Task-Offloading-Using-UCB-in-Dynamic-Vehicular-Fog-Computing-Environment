"""
Vehicular Fog Computing simulation over SUMO/traci.

Configurable 10 / 20 / 30 Fog Nodes (500 m coverage) + 1 Cloud.
Each vehicle connects to exactly one nearest FN.
Fixed arrival rates: 5 or 10 vehicles per second for 300 seconds.
Input data is shared by all scenarios in D:\\Input.
Results are separate for each fn / lambda scenario.

ROUTING (fog_first=False by default; fog node first, then fog vehicle):
--------------------------------------------------------------------------
At every FN, per timeslot, the connected vehicles are split into TASK
vehicles and IDLE vehicles (potential fog vehicles).

  * A task goes to the FN first. Response time = ExeTime + 2*TransTime
    (RSU formula). If the FN still has spare compute this timeslot the
    task stays there.
  * Only if the FN is busy do we look for a NEIGHBOURING idle vehicle
    (fog vehicle). Response time = 4*TransTime + FogVehicleExeTime.
  * If no neighbour is feasible the task falls back onto the FN queue.

MATCHING = UPPER CONFIDENCE BOUND (UCB1), online bandit policy.
When a Fog Node's capacity is busy, a task considers feasible idle fog
vehicles within 50 m. Each available fog vehicle is an arm. UCB1 chooses
an arm using empirical reward plus an exploration bonus. Newly seen arms
are explored before previously tried arms (ties favor original pair weight).
Only one task is assigned to each fog vehicle per FN per timeslot, matching
the Hungarian baseline's one-to-one constraint. If no feasible arm exists,
the task falls back to the FN. Observed task response time/deadline gives
reward in [0,1] to update the arm after the task is processed.

NEIGHBOURS (within 50 m) of every task vehicle, every timeslot, with
direction of movement; relative velocity / connection time as in the notes.

TOTAL VEHICLES
--------------------------------------------------------------------------
Exactly lambda x T (1500 or 3000) departures are scheduled. Unique
vehicles that actually enter SUMO are counted separately because road
congestion can delay departures. The per-timeslot sheet shows:
  vehicles arrived this slot, CUMULATIVE total, vehicles inside
  SUMO, vehicles outside every FN range, then connected / fog / task etc.
The route file is checked against the exact expected count.
"""

import argparse
import itertools
import math
import os
import random
import re
from collections import defaultdict
from datetime import datetime
from queue import PriorityQueue
import xml.etree.ElementTree as ET

import numpy as np
import openpyxl
import sumolib
import traci

INPUT_DIR = r"D:\Input"
OUTPUT_ROOT = r"D:\Results\UCB"



# ============================================================
# EXCEL HELPER: splits big sheets (Excel max = 1,048,576 rows) into
# Name, Name_2, Name_3 ... and clips cells longer than 32,767 chars.
# ============================================================
class SplitSheet:
    MAX_ROWS = 1_000_000
    MAX_CELL = 32000

    def __init__(self, wb, name):
        self.wb, self.name = wb, name
        self.header = None
        self.part = 0
        self.rows_in_part = 0
        self.ws = None
        self._new_part()

    def _new_part(self):
        self.part += 1
        title = self.name if self.part == 1 else f"{self.name}_{self.part}"
        self.ws = self.wb.create_sheet(title[:31])
        self.rows_in_part = 0
        if self.header is not None:
            self.ws.append(self.header)
            self.rows_in_part = 1

    def append(self, row):
        if self.header is None:
            self.header = list(row)
        elif self.rows_in_part >= self.MAX_ROWS:
            self._new_part()
        row = [v[:self.MAX_CELL] if isinstance(v, str) and len(v) > self.MAX_CELL else v
               for v in row]
        self.ws.append(row)
        self.rows_in_part += 1

# ============================================================
# CLOUD
# ============================================================
class Cloud:
    def __init__(self):
        self.id = 0
        self.name = "Cloud"

        self.mips = 44800
        self.CPU_GHz = 3.0
        self.ram = 40000
        self.upBW = 100
        self.downBW = 10000
        self.ratepermips = 0.01

        self.busyPower = 16 * 103
        self.idlePower = 16 * 83.25
        self.energyConsumed = 0
        self.utilization = 0

        self.fog_nodes = {}
        self.vehicle_data = {}
        self.task_data = {}
        self.fog_data = {}

    def add_fog_node(self, fn):
        self.fog_nodes[fn.id] = {
            "id": fn.id, "x": fn.x, "y": fn.y,
            "coverageRadius": fn.coverageRadius,
            "mips": fn.mips, "ram": fn.ram, "parentId": self.id,
        }
        self.fog_data[fn.id] = {
            "vehicles": {}, "tasks": {}, "energyConsumed": 0, "serviceTime": 0,
        }

    def store_vehicle_data(self, fn_id, step, vehicle_id, data):
        fd = self.fog_data.setdefault(
            fn_id, {"vehicles": {}, "tasks": {}, "energyConsumed": 0, "serviceTime": 0}
        )
        fd["vehicles"].setdefault(step, {})[vehicle_id] = data
        self.vehicle_data.setdefault(vehicle_id, []).append({
            "time": step, "fogNode": fn_id, "x": data["x"], "y": data["y"],
            "speed": data["speed"], "distance": data["distance"],
        })

    def store_task_data(self, fn_id, step, vehicle_id, task):
        fd = self.fog_data.setdefault(
            fn_id, {"vehicles": {}, "tasks": {}, "energyConsumed": 0, "serviceTime": 0}
        )
        fd["tasks"].setdefault(step, {})[vehicle_id] = {
            "cpu": task.cpu, "data": task.data,
            "deadline": task.deadline, "speed": task.speed,
        }
        self.task_data.setdefault(vehicle_id, []).append({
            "time": step, "fogNode": fn_id, "cpu": task.cpu, "data": task.data,
            "deadline": task.deadline, "speed": task.speed,
        })

    def store_fn_statistics(self, fn_id, energy, service_time):
        if fn_id in self.fog_data:
            self.fog_data[fn_id]["energyConsumed"] = energy
            self.fog_data[fn_id]["serviceTime"] = service_time

    def print_cloud_summary(self):
        print("\n" + "=" * 60)
        print("CLOUD")
        print("=" * 60)
        print("Cloud ID:", self.id)
        print("Total Fog Nodes:", len(self.fog_nodes))
        print("Total Vehicles Stored:", len(self.vehicle_data))
        print("Total Task Vehicles:", len(self.task_data))
        print()
        for fn_id, info in self.fog_nodes.items():
            print(f"FN {fn_id} | Location=({info['x']:.2f}, {info['y']:.2f}) | "
                  f"MIPS={info['mips']} | RAM={info['ram']} | Parent=Cloud")
        print("=" * 60)


# ============================================================
# FOG NODE
# ============================================================
class FogNode:
    def __init__(self, Id, parentId, x, y, coverageRadius):
        self.id = Id
        self.parentId = parentId
        self.x = x
        self.y = y
        self.coverageRadius = coverageRadius  # 500 m

        self.mips = 3000
        self.CPU_GHz = 3.0
        self.ram = 4000
        self.upBW = 10000
        self.downBW = 10000
        self.ratepermips = 0

        self.busyPower = 107.339
        self.idlePower = 83.433
        self.utilization = np.zeros(300)
        self.energyConsumed = 0
        self.serviceTime = 0
        self.IdleTime = 0

        self.MaxLoad = 0.5 * self.CPU_GHz + ((1 - 0.5) * 4)
        self.Veh_served = []
        self.Q = PriorityQueue()  # tasks that fall back to the FN itself

        self.AvailVehs = []
        self.VehDistance = {}
        self.Weights = {}
        self.AvailableTimeslot = 0


# ============================================================
# MOBILE TASK
# ============================================================
class MobileTask:
    def __init__(self, mobile_id, cpu, data, deadline, speed, veh_id):
        self.mobile_id = mobile_id
        self.cpu = cpu
        self.data = data
        self.deadline = deadline
        self.speed = speed
        self.veh_id = veh_id
        self.waitingTime = 0


# ============================================================
# MOBILE FOG VEHICLE  (an idle vehicle offering spare compute)
# ============================================================
class MobileFogVehicle:
    def __init__(self, veh_id, numeric_id, cpu, ram, connectionTime, speed, x, y):
        self.veh_id = veh_id
        self.numeric_id = numeric_id
        self.cpu = cpu                    # MIPS available
        self.ram = ram                    # MB available capacity
        self.availRam = ram               # depleted as tasks are assigned
        self.connectionTime = connectionTime  # est. dwell time inside the FN (s)
        self.speed = speed
        self.x = x
        self.y = y
        self.FogQ = PriorityQueue()

    def weight(self, connection_time=None):
        # cpu * ram * connection time. During matching the PAIR connection
        # time (task vehicle <-> this fog vehicle) is passed in.
        ct = self.connectionTime if connection_time is None else connection_time
        return self.cpu * self.ram * ct


# ============================================================
# VEHICLE TO FOG CONNECTION (kept for API compatibility)
# ============================================================
class VehicleToFNConn:
    def __init__(self, vid, fn_id, distance):
        self.vid = vid
        self.Fns = fn_id
        self.distanceFN = distance


# ============================================================
# MATCHING
# ============================================================
class UCBMatching:
    def __init__(self, arrivalRate, num_fns):
        self.num_FNs = int(num_fns)
        self.num_HPNs = 1

        self.maxCPU, self.minCPU = 2500, 1000
        self.minDataSize, self.maxDataSize = 100, 150
        self.min_deadline, self.max_deadline = 1, 10

        # Coverage: every FN covers 500 m. Centers need >= 1000 m
        # apart (2 * radius) for zero overlap.
        self.coverageRadius = 500.0
        self.centerDistance = 1000.0

        # FNs are placed in the DENSEST traffic area (middle of the map), not
        # pushed to the edges. Minimum centre-to-centre gap between two FNs;
        # coverage circles may overlap, every vehicle still connects only to
        # its NEAREST FN. With 10 FNs the spacing is relaxed automatically
        # (750 -> 650 -> ... -> 0 m) if they do not fit. Lower it to pack tighter.
        self.fnMinSeparation = 750.0

        # Console report / Excel report sheet at slots 1, 20, 40, 60 ... 300.
        self.report_interval = 20

        # Fixed arrivals: exactly lambda vehicles per second in ALL 300 slots.
        # SUMO starts with an empty-route copy and TraCI inserts the vehicles.
        # This avoids double-inserting vehicles from the route file.
        # Vehicles/routes come from the shared D:\Input fixed-arrival route file.
        # If congestion prevents insertion, actual departed count can be lower.
        self.fixed_arrival = True
        self.arrivalRate = arrivalRate
        self.summary_snapshots = []         # rows of Matching_Summary_By_Slot
        self.scheduled_vehicles = []        # (id, type, route edges, route id) inserted via TraCI
        self.first_slot_arrivals = int(arrivalRate)  # each of 300 slots gets lambda arrivals
        self.inserted_now = 0               # vehicles generated (handed to SUMO) in the current slot
        self._cum_arrived = 0               # cumulative generated vehicles (lambda x slots)
        self.entered_by_step = {}           # vehicles that ACTUALLY entered the road in this slot

        # True  -> EVERY vehicle is served by its nearest FN (no vehicle is left
        #          "outside"; Connected = Tasks + Fog = vehicles on the road).
        # False -> strict 500 m coverage: vehicles beyond every circle are unserved.
        self.connect_all_vehicles = True

        # Routing rule:
        #   True  -> a task goes to the best FEASIBLE neighbouring fog vehicle
        #            (response_FV <= deadline and <= connection time); if none is
        #            feasible it goes to the FN queue.
        #   False -> FN first, fog vehicle only when the FN is busy.
        self.fog_first = False   # FN first; fog vehicles only when the FN is busy

        # Neighbour range of a task vehicle (notes: "Com dist < 50 m").
        self.vehicleMatchRadius = 50.0

        # Connection-time settings for a task-vehicle / neighbour pair.
        self.maxConnectionTime = 300.0   # cap (s)
        self.minRelVelocity = 0.1        # below this (m/s) the pair stays connected

        self.m0, self.m = 2, 2          # BA topology params
        self.timeSlots = 300

        self.numberofVeh = int(arrivalRate * self.timeSlots)
        self.vehicleSpeed = [[0.0] * self.numberofVeh for _ in range(self.timeSlots)]

        self.taskList = {}
        self.taskProbability = 0.50     # ~50% of connected vehicles get a task

        self.logicalTopology = {}
        self.FNs = []
        self.cloud = Cloud()

        # bandwidth used in the RSU / fog-vehicle response-time formulas.
        self.bandwidth = 100

        # Compute-time (s) an FN can commit to within one 1-second timeslot
        # before it counts as "busy".
        self.fn_capacity_per_step = 0.5

        # tie-breaker only -- NOT part of the priority itself.
        self._tie_counter = itertools.count()

        # cumulative matching / response-time stats (for reporting)
        self.TotalTasksOffloadedToFog = 0   # matched to a fog vehicle
        self.TotalTasksAtFN = 0             # executed at the FN
        self.TotalTasksFinished = 0
        self.TotalDeadlineViolations = 0
        self.TotalResponseTime = 0.0
        self.TotalWaitingTime = 0.0
        self.matching_log = []              # rows for the Excel export

        # UCB1 multi-armed bandit state, retained across the 300 time slots.
        # Arms are (FogNode ID, idle fog vehicle ID) pairs.
        self.ucb_arms = {}                 # arm -> {'pulls': int, 'mean': float}
        self.ucb_fn_pulls = defaultdict(int)  # FN ID -> total successful arm selections
        self.ucb_exploration = 1.0         # UCB = mean + c * sqrt(2*ln(N+1)/n)
        self.ucb_selection_log = []       # actual per-task choices and observed rewards
        self.ucb_candidate_pairs = 0
        self.ucb_feasible_pairs = 0
        self.ucb_fn_fallbacks = 0
        self.match_type_by_step_fn_vid = {}  # (step, fn.id, vid) -> ("FOG"/"FN", matched_id)

        # neighbour log (task vehicle -> neighbours + direction, per slot)
        self.neighbour_log = []
        self._nbset = {}                    # (step, fn.id) -> distinct neighbour vehicles
        self.direction_log = []             # per task vehicle: left/right, same/opposite counts

        # per-(timeslot, FN) statistics for the notes' output list
        self.slot_stats = {}

        # unique-vehicle accounting so TOTAL VEHICLES = lambda * T = 3000
        self.expected_total_vehicles = int(arrivalRate * self.timeSlots)
        self.arrived_unique = set()         # every distinct vehicle that ever entered SUMO
        self.covered_unique = set()         # distinct vehicles inside >= 1 FN range at some time
        self.arrivals_by_step = {}          # vehicles departed in this timeslot
        self.cum_arrivals_by_step = {}      # cumulative unique vehicles (ends at 3000)
        self.in_sumo_by_step = {}           # vehicles currently inside SUMO
        self.not_covered_by_step = {}       # in SUMO but outside every FN's 500 m range
        self.route_vehicle_count = 0

        # ONE role per vehicle for the whole run, ONE task per task vehicle.
        self.submitted_numeric = set()      # task vehicles whose single task was already submitted
        self.new_tasks_by_step = {}         # step -> fn.id -> [vid] tasks submitted this slot

        # Robust vehicle-id lookup (SUMO ids aren't always plain integers).
        self._vid_map = {}
        self._next_synthetic_id = self.numberofVeh  # avoid clobbering real ids

        self.createFogDevices(arrivalRate)

    # --------------------------------------------------------
    def expected_arrivals(self, step):
        """Exactly arrivalRate planned arrivals for every timeslot, including slot 1."""
        return self.first_slot_arrivals if step == 0 else max(1, int(round(self.arrivalRate)))

    def scheduled_total(self):
        return sum(self.expected_arrivals(st) for st in range(self.timeSlots))   # lambda x 300

    # --------------------------------------------------------
    def prepare_traci_arrivals(self, src_file):
        """Read the original route file, remember the first lambda*T vehicles
        (in departure order) and write a copy WITHOUT any <vehicle> so SUMO
        starts empty. vTypes / named routes stay in the copy."""
        tree = ET.parse(src_file)
        root = tree.getroot()
        vehicles = root.findall("vehicle")
        vehicles.sort(key=lambda v: float(v.get("depart", "0")))
        need = self.scheduled_total()
        if len(vehicles) != need:
            raise ValueError(
                f"Input route file has {len(vehicles)} vehicles; expected exactly {need}. "
                f"Please check D:\\Input fixed arrival data.")
        self.scheduled_vehicles = []
        for v in vehicles[:need]:
            rt = v.find("route")
            edges = rt.get("edges").split() if rt is not None else None
            self.scheduled_vehicles.append(
                (v.get("id"), v.get("type", "DEFAULT_VEHTYPE"), edges, v.get("route")))
        for v in vehicles:
            root.remove(v)
        os.makedirs(self.results_dir, exist_ok=True)
        out = os.path.join(self.results_dir,
                           f"no_vehicles_lambda{int(self.arrivalRate)}.rou.xml")
        tree.write(out, encoding="UTF-8", xml_declaration=True)
        print(f"{len(self.scheduled_vehicles)} vehicles scheduled for TraCI insertion "
              f"({int(round(self.arrivalRate))} per second). SUMO route file without vehicles: {out}")
        return out

    # --------------------------------------------------------
    def insert_scheduled_arrivals(self, step):
        """Insert exactly `arrivalRate` vehicles now; they enter SUMO in the next
        simulation step, which is reported as timeslot step + 1."""
        per = max(1, int(round(self.arrivalRate)))
        first = self.first_slot_arrivals
        self.inserted_now = 0
        start = 0 if step == 0 else first + (step - 1) * per
        end = first if step == 0 else start + per
        for vid, vtype, edges, route_id in self.scheduled_vehicles[start:end]:
            try:
                if edges is not None:
                    route_id = f"route_{vid}"
                    traci.route.add(route_id, edges)
                # best lane, first free spot, already moving -> not blocked by the
                # vehicle that was inserted just before it
                traci.vehicle.add(vid, route_id, typeID=vtype, depart="now",
                                  departLane="best", departPos="free", departSpeed="max")
                self.inserted_now += 1
            except Exception as e:
                print(f"WARNING: could not insert vehicle {vid} at slot {step + 1}: {e}")

    # --------------------------------------------------------
    def vehicle_numeric_id(self, vid):
        if vid in self._vid_map:
            return self._vid_map[vid]
        digits = re.sub(r"\D", "", vid)
        if digits:
            num = int(digits)
        else:
            num = self._next_synthetic_id
            self._next_synthetic_id += 1
        self._vid_map[vid] = num
        return num

    # --------------------------------------------------------
    def is_task_vehicle(self, numeric_id):
        # fixed for the whole run: ~50% task vehicles, rest are fog vehicles
        return random.Random(numeric_id * 1000003).random() < self.taskProbability

    # --------------------------------------------------------
    def distance(self, p1, p2):
        return math.sqrt((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2)

    # --------------------------------------------------------
    # Direction helpers. SUMO angle: 0 = North, 90 = East (clockwise).
    # --------------------------------------------------------
    def compass(self, angle):
        names = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
        return names[int(((angle % 360.0) + 22.5) // 45) % 8]

    def angle_diff(self, a, b):
        d = abs(a - b) % 360.0
        return 360.0 - d if d > 180.0 else d

    def side(self, angle):
        # Left / right travel as drawn in the notes: LEFT = westward, RIGHT = eastward.
        return "LEFT" if math.sin(math.radians(angle)) < 0 else "RIGHT"

    def is_report_slot(self, step):
        # 1-based slots 1, 20, 40, 60 ... 300
        slot = step + 1
        return slot == 1 or slot % self.report_interval == 0

    # --------------------------------------------------------
    # per-(timeslot, FN) statistics container
    # --------------------------------------------------------
    def _new_stats(self):
        return {
            "connected": 0, "fog_vehicles": 0, "task_vehicles": 0, "new_tasks": 0,
            "veh_left": 0, "veh_right": 0, "nb_same": 0, "nb_opposite": 0,
            "nb_relvel_sum": 0.0, "nb_cnt": 0, "nb_distinct": 0, "tv_with_nb": 0,
            "fn_tasks": 0, "fv_tasks": 0, "energy": 0.0,
            "finished": 0, "not_finished": 0,
            "resp_fn_sum": 0.0, "resp_fn_cnt": 0,
            "resp_fv_sum": 0.0, "resp_fv_cnt": 0,
        }

    def _slot(self, step, fn_id):
        return self.slot_stats.setdefault((step, fn_id), self._new_stats())

    def slot_totals(self, step):
        tot = self._new_stats()
        for fn in self.FNs:
            for k, v in self._slot(step, fn.id).items():
                tot[k] += v
        return tot

    @staticmethod
    def _avg(total, count):
        return total / count if count else 0.0

    # --------------------------------------------------------
    def create_coverage_circle(self, fn_id, x, y, radius, n=64):
        points = [
            (x + radius * math.cos(2 * math.pi * i / n),
             y + radius * math.sin(2 * math.pi * i / n))
            for i in range(n)
        ]
        try:
            traci.polygon.add(f"Coverage_{fn_id}", points, (255, 0, 0, 100),
                               False, "FogCoverage", 5, 2)
        except Exception as e:
            print(f"Could not draw coverage for FN {fn_id}: {e}")

    def display_fog_node(self, fn_id, x, y):
        try:
            traci.poi.add(f"FN_{fn_id}", x, y, (255, 0, 0, 255), "FogNode",
                           20, "", 30, 30, 0)
            self.create_coverage_circle(fn_id, x, y, self.coverageRadius)
            try:
                traci.poi.highlight(f"FN_{fn_id}", color=(255, 0, 0, 255),
                                     size=25, alphaMax=255, duration=-1)
            except Exception:
                pass
            print(f"Displayed FN {fn_id} on SUMO map")
        except Exception as e:
            print(f"Could not display FN {fn_id}: {e}")

    def display_cloud(self, x, y):
        try:
            traci.poi.add("Cloud_0", x, y, (0, 100, 255, 255), "Cloud",
                           30, "", 40, 40, 0)
            try:
                traci.poi.highlight("Cloud_0", color=(0, 100, 255, 255),
                                     size=35, alphaMax=255, duration=-1)
            except Exception:
                pass
            print("Cloud displayed on SUMO map")
        except Exception as e:
            print("Could not display Cloud:", e)

    # ========================================================
    # FOG NODE PLACEMENT: density-based selection, relaxing the
    # required spacing (750 -> ... -> 0 m) if the map is too small.
    # ========================================================
    def select_fog_locations(self, sorted_junctions, junction_positions):
        """Density-based placement. density(junction) = total route traffic of all
        junctions within one coverage radius (500 m). The densest junction is
        taken first, then the next densest that is at least fnMinSeparation
        away, etc. -> the FNs sit in the busy centre of the map."""
        traffic = {jid: score for jid, score in sorted_junctions
                   if jid in junction_positions}
        if not traffic:
            return []

        ids = list(traffic.keys())
        density = {}
        for a in ids:
            pa = junction_positions[a]
            density[a] = sum(traffic[b] for b in ids
                             if self.distance(pa, junction_positions[b]) <= self.coverageRadius)

        candidates = [{"id": j, "pos": junction_positions[j],
                       "traffic": traffic[j], "density": density[j]} for j in ids]
        candidates.sort(key=lambda c: c["density"], reverse=True)

        for min_dist in (self.fnMinSeparation, 650.0, 550.0, 450.0, 350.0, 250.0, 150.0, 0.0):
            deployed = []
            for c in candidates:
                if all(self.distance(c["pos"], s["pos"]) >= min_dist for s in deployed):
                    deployed.append(c)
                    if len(deployed) == self.num_FNs:
                        break
            if len(deployed) >= self.num_FNs:
                print(f"Selected {self.num_FNs} Fog Nodes in the highest-density area "
                      f"(minimum centre distance >= {min_dist:.0f} m)")
                return deployed[:self.num_FNs]

        return deployed  # best effort, caller checks length

    # ========================================================
    # Build an ad-hoc fog vehicle out of an idle vehicle
    # ========================================================
    def create_fog_vehicle(self, vid, numeric_id, x, y, speed, fn):
        seedrandom = random.Random(numeric_id * 2000003)  # different stream than tasks
        cpu = (self.maxCPU - self.minCPU) * seedrandom.random() + self.minCPU
        ram = (self.maxDataSize * 4 - self.maxDataSize) * seedrandom.random() + self.maxDataSize * 2

        safe_speed = speed if speed > 0 else 1.0
        connectionTime = min((2 * self.coverageRadius) / safe_speed, 300.0)

        return MobileFogVehicle(vid, numeric_id, cpu, ram, connectionTime, speed, x, y)

    # ========================================================
    # Neighbours of ONE task vehicle, with direction of movement.
    #   same direction (heading differs <= 90 deg): rel. vel = |Vk - Vn|
    #   opposite direction:                         rel. vel =  Vk + Vn
    #   connection time = distance / relative velocity (capped)
    # ========================================================
    def find_neighbours(self, tv_vid, connected_vids, idle_set,
                         veh_positions, veh_angles):
        tx, ty, tspeed, _ = veh_positions[tv_vid]
        tangle = veh_angles.get(tv_vid, 0.0)

        neighbours = []
        for nvid in connected_vids:
            if nvid == tv_vid:
                continue
            nx, ny, nspeed, nnum = veh_positions[nvid]
            d = self.distance((tx, ty), (nx, ny))
            if d > self.vehicleMatchRadius:
                continue

            nangle = veh_angles.get(nvid, 0.0)
            same_direction = self.angle_diff(tangle, nangle) <= 90.0
            rel_vel = abs(tspeed - nspeed) if same_direction else (tspeed + nspeed)

            if rel_vel < self.minRelVelocity:
                conn_time = self.maxConnectionTime
            else:
                conn_time = min(d / rel_vel, self.maxConnectionTime)

            neighbours.append({
                "vid": nvid,
                "numeric_id": nnum,
                "role": "IDLE" if nvid in idle_set else "TASK",
                "speed": nspeed,
                "angle": nangle,
                "compass": self.compass(nangle),
                "side": self.side(nangle),
                "distance": d,
                "relation": "SAME" if same_direction else "OPPOSITE",
                "rel_vel": rel_vel,
                "conn_time": conn_time,
            })

        neighbours.sort(key=lambda n: n["distance"])
        return neighbours

    def log_neighbours(self, step, fn, tv_vid, veh_positions, veh_angles, neighbours):
        _, _, tspeed, tnum = veh_positions[tv_vid]
        tangle = veh_angles.get(tv_vid, 0.0)
        tcompass = self.compass(tangle)
        tside = self.side(tangle)
        head = [step, fn.id, tnum, round(tspeed, 2), round(tangle, 1), tcompass, tside]

        # per task vehicle: how many neighbours go the SAME / OPPOSITE way,
        # and how many go LEFT / RIGHT, plus their relative velocity.
        same = sum(1 for n in neighbours if n["relation"] == "SAME")
        opp = len(neighbours) - same
        left = sum(1 for n in neighbours if n["side"] == "LEFT")
        right = len(neighbours) - left
        idle_n = sum(1 for n in neighbours if n["role"] == "IDLE")
        relsum = sum(n["rel_vel"] for n in neighbours)
        avg_rel = relsum / len(neighbours) if neighbours else 0.0
        self.direction_log.append([step, fn.id, tnum, tside, len(neighbours),
                                   same, opp, left, right, idle_n, round(avg_rel, 2)])
        st = self._slot(step, fn.id)
        st["nb_same"] += same
        st["nb_opposite"] += opp
        st["nb_relvel_sum"] += relsum
        st["nb_cnt"] += len(neighbours)
        nbs = self._nbset.setdefault((step, fn.id), set())
        nbs.update(n["vid"] for n in neighbours)
        st["nb_distinct"] = len(nbs)
        if neighbours:
            st["tv_with_nb"] += 1

        if not neighbours:
            self.neighbour_log.append(head + ["NONE"] + [""] * 9)
            return
        for nb in neighbours:
            self.neighbour_log.append(head + [
                nb["numeric_id"], nb["role"], round(nb["speed"], 2),
                round(nb["angle"], 1), nb["compass"], nb["side"],
                round(nb["distance"], 2),
                nb["relation"], round(nb["rel_vel"], 2), round(nb["conn_time"], 2),
            ])

    # ========================================================
    # FN first, then UCB1 (Upper Confidence Bound) fog-vehicle selection.
    # Each eligible idle fog vehicle can serve only one task in a FN/slot.
    # ========================================================
    def ucb_score(self, fn_id, fog_vehicle_id):
        """UCB1 selection score based on feedback from completed assignments.

        Newly encountered fog vehicles are always explored first. Each FN
        maintains its own bandit history, so arms from different FNs do not
        contaminate each other's mean rewards.
        """
        arm = (fn_id, fog_vehicle_id)
        stats = self.ucb_arms.get(arm)
        if stats is None or stats["pulls"] == 0:
            return float("inf")
        total = self.ucb_fn_pulls[fn_id]
        bonus = self.ucb_exploration * math.sqrt(
            2.0 * math.log(max(2, total + 1)) / stats["pulls"]
        )
        return stats["mean"] + bonus

    def match_and_queue_tasks(self, fn, step, task_vids, idle_vids,
                               veh_positions, veh_angles, connected_vids):
        idle_set = set(idle_vids)
        fog_vehicles = []
        fog_by_vid = {}
        for vid in idle_vids:
            x, y, speed, numeric_id = veh_positions[vid]
            fv = self.create_fog_vehicle(vid, numeric_id, x, y, speed, fn)
            fog_vehicles.append(fv)
            fog_by_vid[vid] = fv

        tasks_with_ids = []
        for vid in task_vids:
            numeric_id = veh_positions[vid][3]
            task = self.taskList.get((step, numeric_id))
            if task is not None:
                tasks_with_ids.append((vid, numeric_id, task))
        tasks_with_ids.sort(key=lambda t: (t[2].deadline, t[1]))

        # Keep the FN-first rule identical to the previous two experiments.
        fn_committed_time = 0.0
        overflow = []
        for vid, numeric_id, task in tasks_with_ids:
            transmission_time = task.data / self.bandwidth
            fn_exe_time = task.cpu / fn.mips
            fn_response_time = fn_exe_time + 2 * transmission_time
            priority_key = (task.deadline, numeric_id, next(self._tie_counter))
            busy = fn_committed_time + fn_exe_time > self.fn_capacity_per_step
            if not self.fog_first and not busy:
                task.exeTime = fn_exe_time
                task.responseTime = fn_response_time
                fn.Q.put((*priority_key, task))
                fn_committed_time += fn_exe_time
                self.TotalTasksAtFN += 1
                self.match_type_by_step_fn_vid[(step, fn.id, vid)] = ("FN", None)
            else:
                overflow.append((vid, numeric_id, task, transmission_time,
                                 fn_exe_time, fn_response_time, priority_key))

        # Sequential bandit decisions for overflow tasks, deadline first.
        # The one-task-per-fog-vehicle restriction makes UCB comparable with
        # the Hungarian solver's single-assignment capacity assumption.
        used_fog_vehicles = set()
        for vid, numeric_id, task, tt, fn_exe_time, fn_response_time, priority_key in overflow:
            candidates = []
            for nb in self.find_neighbours(
                    vid, connected_vids, idle_set, veh_positions, veh_angles):
                if nb["role"] != "IDLE":
                    continue
                fv = fog_by_vid[nb["vid"]]
                if fv.veh_id in used_fog_vehicles:
                    continue
                self.ucb_candidate_pairs += 1
                if fv.availRam < task.data:
                    continue
                exe_time = task.cpu / fv.cpu
                response_time = 4 * tt + exe_time
                if response_time > task.deadline or response_time > nb["conn_time"]:
                    continue
                self.ucb_feasible_pairs += 1
                score = self.ucb_score(fn.id, fv.veh_id)
                # Weight is ONLY a deterministic tie-break (not the UCB reward).
                weight = fv.weight(nb["conn_time"])
                candidates.append((score, weight, fv, exe_time, response_time))

            if candidates:
                # Select highest UCB. For untested arms (score=+inf), use
                # original weight as a tie-breaker for reproducible exploration.
                score, _weight, fv, exe_time, response_time = max(
                    candidates, key=lambda c: (c[0], c[1], str(c[2].veh_id))
                )
                task.exeTime = exe_time
                task.responseTime = response_time
                fv.availRam -= task.data
                fv.FogQ.put((*priority_key, task))
                used_fog_vehicles.add(fv.veh_id)
                self.TotalTasksOffloadedToFog += 1
                self.match_type_by_step_fn_vid[(step, fn.id, vid)] = ("FOG", fv.veh_id)

                arm = (fn.id, fv.veh_id)
                old_stats = self.ucb_arms.get(arm, {"pulls": 0, "mean": 0.0})
                task._ucb_arm = arm
                task._ucb_metadata = (
                    step + 1, fn.id, numeric_id, fv.veh_id,
                    old_stats["pulls"], old_stats["mean"],
                    "EXPLORE" if math.isinf(score) else round(score, 6),
                    round(response_time, 6),
                )
            else:
                self.ucb_fn_fallbacks += 1
                task.exeTime = fn_exe_time
                task.responseTime = fn_response_time
                fn.Q.put((*priority_key, task))
                fn_committed_time += fn_exe_time
                self.TotalTasksAtFN += 1
                self.match_type_by_step_fn_vid[(step, fn.id, vid)] = ("FN", None)
        return fog_vehicles

    # ========================================================
    # Drain the priority queues, chaining waiting time in
    # (deadline, vehicle_id) order; fills the per-timeslot statistics.
    # ========================================================
    def process_priority_queues(self, fn, step, fog_vehicles):
        stats = self._slot(step, fn.id)

        def drain(queue, location_label, location_id):
            waitingtime = 0.0
            processed = 0
            while not queue.empty():
                deadline, veh_id, _tie, task = queue.get()
                task.waitingTime = 0.0 if processed == 0 else waitingtime
                processed += 1

                totalResponse = task.responseTime + task.waitingTime
                deadline_met = totalResponse <= task.deadline

                # Update bandit ONLY after the chosen fog vehicle has executed
                # the task. Reward 1 = low latency relative to deadline,
                # reward 0 = deadline missed; always bounded in [0, 1].
                if location_label == "FOG_VEHICLE" and hasattr(task, "_ucb_arm"):
                    arm = task._ucb_arm
                    reward = (max(0.0, 1.0 - totalResponse / max(task.deadline, 1e-9))
                              if deadline_met else 0.0)
                    stats_arm = self.ucb_arms.setdefault(arm, {"pulls": 0, "mean": 0.0})
                    stats_arm["pulls"] += 1
                    stats_arm["mean"] += (reward - stats_arm["mean"]) / stats_arm["pulls"]
                    self.ucb_fn_pulls[fn.id] += 1
                    self.ucb_selection_log.append(list(task._ucb_metadata) + [
                        round(totalResponse, 6), round(task.deadline, 6),
                        round(reward, 6), "Yes" if deadline_met else "No"
                    ])

                self.TotalResponseTime += totalResponse
                self.TotalWaitingTime += task.waitingTime
                if deadline_met:
                    self.TotalTasksFinished += 1
                    stats["finished"] += 1
                else:
                    self.TotalDeadlineViolations += 1
                    stats["not_finished"] += 1

                if location_label == "FN":
                    stats["resp_fn_sum"] += totalResponse
                    stats["resp_fn_cnt"] += 1
                else:
                    stats["resp_fv_sum"] += totalResponse
                    stats["resp_fv_cnt"] += 1

                self.matching_log.append([
                    step, fn.id, veh_id, location_label, location_id,
                    round(task.responseTime, 5), round(task.waitingTime, 5),
                    round(totalResponse, 5), round(task.deadline, 5),
                    "Yes" if deadline_met else "No",
                ])

                waitingtime = task.exeTime

        drain(fn.Q, "FN", fn.id)
        for fv in fog_vehicles:
            if not fv.FogQ.empty():
                drain(fv.FogQ, "FOG_VEHICLE", fv.veh_id)

    # ========================================================
    # CREATE FOG DEVICES / RUN SIMULATION
    # ========================================================
    def createFogDevices(self, arrivalRate):
        cloud = self.cloud
        print("\n" + "=" * 60)
        print("CREATING CLOUD")
        print("=" * 60)
        print("Cloud ID:", cloud.id, "| MIPS:", cloud.mips, "| RAM:", cloud.ram)
        print("=" * 60)

        net_file = os.path.join(INPUT_DIR, "Traffic.net.xml")
        route_file = os.path.join(INPUT_DIR,
                                  f"fixed_arrival_lambda{int(arrivalRate)}.rou.xml")
        config_file = os.path.join(INPUT_DIR,
                                   f"Simulation{int(arrivalRate)}.sumocfg")
        self.results_dir = os.path.join(
            OUTPUT_ROOT, f"fn_{self.num_FNs}")

        # Fail early rather than silently using the wrong traffic or road network.
        for required in (net_file, route_file, config_file):
            if not os.path.isfile(required):
                raise FileNotFoundError(f"Required D:\\Input file not found: {required}")
        vehicles_in_route = len(ET.parse(route_file).getroot().findall("vehicle"))
        if vehicles_in_route != self.expected_total_vehicles:
            raise ValueError(
                f"{route_file}: {vehicles_in_route} vehicles found, "
                f"expected {self.expected_total_vehicles} (lambda * 300).")

        # SUMO reads Simulation5 or Simulation10. Override its network and route
        # explicitly to guarantee the common D:\Input inputs are used.
        sumoCmd = ["sumo-gui", "-c", config_file,
                   "--net-file", net_file,
                   "--begin", "0", "--end", str(self.timeSlots),
                   "--step-length", "1"]
        if self.fixed_arrival:
            empty_route_file = self.prepare_traci_arrivals(route_file)
            sumoCmd += ["--route-files", empty_route_file]
        else:
            sumoCmd += ["--route-files", route_file]
        print(f"SUMO configuration: {config_file}")
        print(f"Shared network: {net_file}")
        print(f"Fixed arrival route: {route_file}")
        print(f"Output folder: {self.results_dir}")
        print("Starting SUMO GUI... (started via Python/TraCI)")
        traci.start(sumoCmd)

        print("Loading network...")
        net = sumolib.net.readNet(net_file)

        edge_to_junction = {
            e.getID(): e.getToNode().getID()
            for e in net.getEdges() if not e.getID().startswith(":")
        }

        print("Loading route file...")
        root = ET.parse(route_file).getroot()

        # check that the route file really holds lambda * T = 3000 vehicles
        self.route_vehicle_count = len(root.findall("vehicle"))
        print(f"Vehicles defined in route file: {self.route_vehicle_count} "
              f"(expected {self.expected_total_vehicles} = lambda x T)")
        if self.route_vehicle_count != self.expected_total_vehicles:
            raise ValueError("Route file count does not match lambda x 300.")

        junction_traffic = defaultdict(int)
        for vehicle in root.findall("vehicle"):
            route = vehicle.find("route")
            if route is None:
                continue
            for edge_id in route.attrib["edges"].split():
                if edge_id in edge_to_junction:
                    junction_traffic[edge_to_junction[edge_id]] += 1

        sorted_junctions = sorted(junction_traffic.items(), key=lambda x: x[1], reverse=True)
        junction_positions = {
            n.getID(): n.getCoord() for n in net.getNodes() if not n.getID().startswith(":")
        }

        # ----------------------------------------------------
        print("\n" + "=" * 60)
        print(f"DEPLOYING EXACTLY {self.num_FNs} FOG NODES")
        print("=" * 60)

        deployed_fogs = self.select_fog_locations(sorted_junctions, junction_positions)

        if len(deployed_fogs) < self.num_FNs:
            print("\n" + "=" * 60 + "\nERROR\n" + "=" * 60)
            print("Requested Fog Nodes:", self.num_FNs)
            print("Fog Nodes selected:", len(deployed_fogs))
            print("Valid junctions:", len(junction_positions))
            traci.close()
            raise RuntimeError(f"Could not create exactly {self.num_FNs} Fog Nodes.")

        self.FNs = []
        for i, fog in enumerate(deployed_fogs):
            x, y = fog["pos"]
            fn = FogNode(Id=i, parentId=cloud.id, x=x, y=y,
                         coverageRadius=self.coverageRadius)
            fn.AvailVehs = [[] for _ in range(self.timeSlots)]
            self.FNs.append(fn)
            cloud.add_fog_node(fn)
            self.display_fog_node(i, x, y)
            print(f"FN {i} | Junction={fog['id']} | Traffic={fog['traffic']} | "
                  f"Location=({x:.2f}, {y:.2f}) | Coverage={self.coverageRadius:.0f} m | Parent=Cloud")

        # ----------------------------------------------------
        print("\n" + "-" * 60 + "\nFOG NODE DISTANCE CHECK\n" + "-" * 60)
        min_found = float("inf")
        for i in range(len(self.FNs)):
            for j in range(i + 1, len(self.FNs)):
                d = self.distance((self.FNs[i].x, self.FNs[i].y),
                                   (self.FNs[j].x, self.FNs[j].y))
                min_found = min(min_found, d)
                print(f"FN {i} <-> FN {j} : {d:.2f} m")
        print(f"\nMinimum FN-to-FN distance: {min_found:.2f} m")
        print(f"Required for zero overlap: {2 * self.coverageRadius:.2f} m")
        print("STATUS:", "Fog Node coverage areas do NOT overlap."
              if min_found >= 2 * self.coverageRadius else
              "Coverage circles overlap by design (FNs are in the densest area); "
              "each vehicle still connects only to its NEAREST FN.")
        print("-" * 60)

        print("\n" + "=" * 60)
        print("TOTAL FOG NODES CREATED:", len(self.FNs))
        print(f"FOG NODE COVERAGE: {self.coverageRadius:.0f} meters")
        print("=" * 60)
        if len(self.FNs) != self.num_FNs:
            raise RuntimeError(f"ERROR: Exactly {self.num_FNs} Fog Nodes were not created.")
        print(f"SUCCESS: Exactly {self.num_FNs} Fog Nodes created.\nAll Fog Nodes connected to Cloud.")
        print("=" * 60)

        cloud_x = sum(fn.x for fn in self.FNs) / len(self.FNs) if self.FNs else 6925
        cloud_y = sum(fn.y for fn in self.FNs) / len(self.FNs) if self.FNs else 2045
        self.display_cloud(cloud_x, cloud_y)

        self.build_BA_topology(self.FNs)

        # ----------------------------------------------------
        print("\n" + "=" * 60 + f"\nSTARTING {self.timeSlots} SECOND SIMULATION\n" + "=" * 60)

        task_vehicle_by_step, idle_vehicle_by_step, range_vehicle_by_step = {}, {}, {}

        for step in range(self.timeSlots):
            if self.fixed_arrival:
                self.insert_scheduled_arrivals(step)
            traci.simulationStep()
            vehicles = traci.vehicle.getIDList()

            # count every distinct vehicle exactly once (up to lambda * 300)
            departed = traci.simulation.getDepartedIDList()
            self.arrived_unique.update(departed)
            self.arrived_unique.update(vehicles)
            # ARRIVAL = vehicles generated in this slot (exactly lambda). A
            # vehicle that SUMO cannot place on the road at once (entry blocked by
            # traffic) is still counted as arrived and enters a moment later; the
            # actual road entries are kept separately in entered_by_step.
            self.entered_by_step[step] = len(departed)
            self.arrivals_by_step[step] = self.inserted_now if self.fixed_arrival else len(departed)
            self._cum_arrived += self.arrivals_by_step[step]
            self.cum_arrivals_by_step[step] = self._cum_arrived
            self.in_sumo_by_step[step] = len(vehicles)

            task_vehicle_by_step[step] = {}
            idle_vehicle_by_step[step] = {}
            range_vehicle_by_step[step] = {}

            for fn in self.FNs:
                fn.AvailVehs[step] = []
                fn.VehDistance = {}

            # --------------------------------------------
            # CONNECT: NEAREST-FN-ONLY.
            # --------------------------------------------
            veh_positions = {}   # vid -> (x, y, speed, numeric_id)
            veh_angles = {}      # vid -> heading in degrees (0 = N, clockwise)
            nearest_fn = {}      # vid -> (fn, distance) of the closest in-range FN

            for fn in self.FNs:
                range_vehicle_by_step[step][fn.id] = []

            for vid in vehicles:
                try:
                    x, y = traci.vehicle.getPosition(vid)
                    speed = traci.vehicle.getSpeed(vid)
                    angle = traci.vehicle.getAngle(vid)
                    numeric_id = self.vehicle_numeric_id(vid)
                except Exception:
                    continue
                veh_positions[vid] = (x, y, speed, numeric_id)
                veh_angles[vid] = angle

                if numeric_id < self.numberofVeh:
                    self.vehicleSpeed[step][numeric_id] = speed

                for fn in self.FNs:
                    d = math.sqrt((x - fn.x) ** 2 + (y - fn.y) ** 2)
                    if d > self.coverageRadius:
                        continue
                    range_vehicle_by_step[step][fn.id].append(vid)
                    if vid not in nearest_fn or d < nearest_fn[vid][1]:
                        nearest_fn[vid] = (fn, d)

            # vehicles beyond every 500 m circle (counted only for information)
            beyond = len(veh_positions) - len(nearest_fn)
            if self.connect_all_vehicles:
                for vid, (vx, vy, _s, _n) in veh_positions.items():
                    if vid in nearest_fn:
                        continue
                    best = min(self.FNs, key=lambda f: (vx - f.x) ** 2 + (vy - f.y) ** 2)
                    nearest_fn[vid] = (best, math.hypot(vx - best.x, vy - best.y))
            self.covered_unique.update(nearest_fn.keys())
            self.not_covered_by_step[step] = beyond

            for vid, (fn, d) in nearest_fn.items():
                fn.AvailVehs[step].append(vid)
                fn.VehDistance[vid] = d

            # --------------------------------------------
            # Task/idle split, then neighbour discovery + matching +
            # queue draining per FN.
            # --------------------------------------------
            for fn in self.FNs:
                task_vehicle_by_step[step][fn.id] = []
                idle_vehicle_by_step[step][fn.id] = []
                self.new_tasks_by_step.setdefault(step, {})[fn.id] = []

                for vid in fn.AvailVehs[step]:
                    x, y, speed, numeric_id = veh_positions[vid]
                    distance = fn.VehDistance[vid]

                    cloud.store_vehicle_data(fn.id, step, numeric_id, {
                        "x": x, "y": y, "speed": speed, "distance": distance,
                    })

                    if not self.is_task_vehicle(numeric_id):
                        idle_vehicle_by_step[step][fn.id].append(vid)
                        continue

                    task_vehicle_by_step[step][fn.id].append(vid)
                    if numeric_id in self.submitted_numeric:
                        continue   # its single task was already submitted earlier
                    self.submitted_numeric.add(numeric_id)
                    self.new_tasks_by_step[step][fn.id].append(vid)

                    seedrandom = random.Random(numeric_id * 1000003)
                    cpuCycle = (self.maxCPU - self.minCPU) * seedrandom.random() + self.minCPU
                    dataSize = (self.maxDataSize - self.minDataSize) * seedrandom.random() + self.minDataSize
                    deadline = (self.max_deadline - self.min_deadline) * seedrandom.random() + self.min_deadline
                    task_speed = speed if speed > 0 else 1

                    task = MobileTask(numeric_id, cpuCycle, dataSize, deadline,
                                       task_speed, numeric_id)
                    self.taskList[(step, numeric_id)] = task
                    cloud.store_task_data(fn.id, step, numeric_id, task)

                stats = self._slot(step, fn.id)
                stats["connected"] = len(fn.AvailVehs[step])
                stats["fog_vehicles"] = len(idle_vehicle_by_step[step][fn.id])
                stats["task_vehicles"] = len(task_vehicle_by_step[step][fn.id])
                stats["new_tasks"] = len(self.new_tasks_by_step[step][fn.id])
                stats["veh_left"] = sum(1 for v in fn.AvailVehs[step]
                                        if self.side(veh_angles[v]) == "LEFT")
                stats["veh_right"] = stats["connected"] - stats["veh_left"]

                # Neighbours (<= 50 m), direction, relative velocity for EVERY
                # connected task vehicle in EVERY timeslot (as in the notes).
                connected_now = fn.AvailVehs[step]
                idle_now = set(idle_vehicle_by_step[step][fn.id])
                for tv in task_vehicle_by_step[step][fn.id]:
                    nbs = self.find_neighbours(tv, connected_now, idle_now,
                                               veh_positions, veh_angles)
                    self.log_neighbours(step, fn, tv, veh_positions, veh_angles, nbs)

                fog_vehicles = self.match_and_queue_tasks(
                    fn, step,
                    self.new_tasks_by_step[step][fn.id],
                    idle_vehicle_by_step[step][fn.id],
                    veh_positions, veh_angles,
                    fn.AvailVehs[step],
                )
                self.process_priority_queues(fn, step, fog_vehicles)

            # --------------------------------------------
            # Energy & service time (tasks executed IN THE FN only).
            #   busy slot (>= 1 task executed in FN) -> busyPower
            #   otherwise                            -> idlePower
            # --------------------------------------------
            for fn in self.FNs:
                task_vids = self.new_tasks_by_step[step][fn.id]
                fn_only_tasks = [
                    vid for vid in task_vids
                    if self.match_type_by_step_fn_vid.get((step, fn.id, vid), ("FN", None))[0] == "FN"
                ]
                energy_this_slot = fn.busyPower if fn_only_tasks else fn.idlePower
                fn.energyConsumed += energy_this_slot

                stats = self._slot(step, fn.id)
                stats["energy"] = energy_this_slot
                stats["fn_tasks"] = len(fn_only_tasks)
                stats["fv_tasks"] = len(task_vids) - len(fn_only_tasks)

                for vid in fn_only_tasks:
                    numeric_id = veh_positions[vid][3]
                    task = self.taskList.get((step, numeric_id))
                    if task is not None:
                        fn.serviceTime += task.cpu / fn.mips

            # --------------------------------------------
            if self.is_report_slot(step):
                self.summary_snapshots.append(self.take_summary_snapshot(step))
                self._print_step_status(step, vehicles, range_vehicle_by_step,
                                         task_vehicle_by_step, idle_vehicle_by_step)

        for fn in self.FNs:
            cloud.store_fn_statistics(fn.id, fn.energyConsumed, fn.serviceTime)

        cloud.print_cloud_summary()

        print("\n" + "=" * 60 + "\nFOG NODE BA TOPOLOGY\n" + "=" * 60)
        for fn_id, neighbours in self.logicalTopology.items():
            print(f"FN {fn_id} -> {neighbours}")
        print("=" * 60)

        print("\n" + "=" * 60 + "\nUCB MATCHING SUMMARY\n" + "=" * 60)
        print("TOTAL VEHICLES SCHEDULED (lambda in each of 300 slots):", self._cum_arrived,
              f"| planned = {self.scheduled_total() if self.fixed_arrival else self.expected_total_vehicles}")
        print("Vehicles that actually entered the road (unique):", len(self.arrived_unique),
              f"| still waiting to enter at the end: {self._cum_arrived - len(self.arrived_unique)}")
        print("Vehicles that were connected to an FN:", len(self.covered_unique))
        bad_arr = [st + 1 for st in range(self.timeSlots)
                   if self.arrivals_by_step.get(st, 0) != self.expected_arrivals(st)]
        print("ARRIVAL CHECK (lambda each slot): slots that differ:",
              len(bad_arr),
              (bad_arr[:20] if bad_arr else "(none - arrivals are exactly as planned)"))
        print("Vehicles never connected to any FN:",
              len(self.arrived_unique) - len(self.covered_unique))
        n_task_veh, n_fog_veh, n_never = self.vehicle_role_totals()
        print("Total task vehicles:", n_task_veh, "| Total fog (idle) vehicles:", n_fog_veh,
              f"| sum = {n_task_veh + n_fog_veh}")
        print("Task vehicles that never reached an FN (no task submitted):", n_never)
        print("Tasks submitted:", len(self.submitted_numeric))
        print("Tasks offloaded to a fog vehicle:", self.TotalTasksOffloadedToFog)
        print("Tasks executed at the FN:", self.TotalTasksAtFN)
        print("Tasks finished within deadline:", self.TotalTasksFinished)
        print("Deadline violations:", self.TotalDeadlineViolations)
        print("NOT FINISHED in total (violations + never covered):",
              self.TotalDeadlineViolations + n_never)
        print(f"Total FN energy over {self.timeSlots} s (all FNs): "
              f"{sum(fn.energyConsumed for fn in self.FNs):.3f}")
        print("=" * 60)

        self.save_cloud_data(arrivalRate, task_vehicle_by_step,
                              idle_vehicle_by_step, range_vehicle_by_step)

        traci.close()
        if self.fixed_arrival and os.path.isfile(empty_route_file):
            os.remove(empty_route_file)  # temporary file is not an input for subsequent runs
        print("\n" + "=" * 60)
        print(f"SIMULATION COMPLETED\n{self.timeSlots} TIME SLOTS COMPLETED\n"
              f"{self.num_FNs} FOG NODES USED\n{self.coverageRadius:.0f} METER COVERAGE USED")
        print("=" * 60)

    # --------------------------------------------------------
    def vehicle_role_totals(self):
        nums = [self.vehicle_numeric_id(v) for v in self.arrived_unique]
        task = [n for n in nums if self.is_task_vehicle(n)]
        never = [n for n in task if n not in self.submitted_numeric]
        return len(task), len(nums) - len(task), len(never)

    # --------------------------------------------------------
    def take_summary_snapshot(self, step):
        """Cumulative Matching_Summary values as they stand at the end of this slot."""
        n_task_veh, n_fog_veh, n_never = self.vehicle_role_totals()
        return [
            step + 1,
            self.arrivals_by_step.get(step, 0),
            self.expected_total_vehicles,
            self.cum_arrivals_by_step.get(step, 0),
            len(self.arrived_unique),
            self.cum_arrivals_by_step.get(step, 0) - len(self.arrived_unique),
            self.route_vehicle_count,
            len(self.covered_unique),
            len(self.arrived_unique) - len(self.covered_unique),
            n_task_veh, n_fog_veh, n_never,
            len(self.submitted_numeric),
            self.TotalDeadlineViolations + n_never,
            self.TotalTasksOffloadedToFog,
            self.TotalTasksAtFN,
            self.TotalTasksFinished,
            self.TotalDeadlineViolations,
            round(self.TotalResponseTime, 7),
            round(self.TotalWaitingTime, 7),
            round(sum(fn.energyConsumed for fn in self.FNs), 3),
        ]

    # --------------------------------------------------------
    def _print_step_status(self, step, vehicles, range_vehicle_by_step,
                            task_vehicle_by_step, idle_vehicle_by_step):
        print(f"\n{'=' * 75}\nTIME SLOT: {step + 1}/{self.timeSlots}")
        print(f"SUMO VEHICLES NOW: {len(vehicles)} | ARRIVED THIS SLOT: "
              f"{self.arrivals_by_step.get(step, 0)} | "
              f"TOTAL ARRIVED SO FAR: {self.cum_arrivals_by_step.get(step, 0)} "
              f"/ {self.expected_total_vehicles}")
        if not self.connect_all_vehicles:
            print(f"OUTSIDE EVERY FN RANGE: {self.not_covered_by_step.get(step, 0)}")
        print("-" * 75)

        total_connected = total_tasks = total_idle = 0
        for fn in self.FNs:
            in_range = range_vehicle_by_step[step][fn.id]
            connected = fn.AvailVehs[step]
            tasks = task_vehicle_by_step[step][fn.id]
            idle = idle_vehicle_by_step[step][fn.id]

            total_connected += len(connected)
            total_tasks += len(tasks)
            total_idle += len(idle)

            print(f"FN {fn.id} | In Range: {len(in_range)} | "
                  f"Connected: {len(connected)} | Tasks: {len(tasks)} | "
                  f"Idle: {len(idle)}")

            if len(connected) != len(tasks) + len(idle):
                print(f"WARNING: FN {fn.id} count mismatch!")

        print("-" * 75)
        print(f"TOTAL CONNECTED: {total_connected}")
        print(f"TOTAL TASK VEHICLES (connected): {total_tasks} | "
              f"NEW TASKS THIS SLOT: {self.slot_totals(step)['new_tasks']}")
        print(f"TOTAL IDLE VEHICLES (fog vehicles): {total_idle}")
        print(f"\nCHECK: Connected = Tasks + Idle")
        print(f"{total_connected} = {total_tasks} + {total_idle}")

        tot = self.slot_totals(step)
        print("-" * 75)
        print(f"FN ENERGY THIS SLOT (tasks executed in FN): {tot['energy']:.3f}")
        print(f"TASKS EXECUTED IN FN: {tot['fn_tasks']} | ON FOG VEHICLES: {tot['fv_tasks']}")
        print(f"FINISHED WITHIN DEADLINE: {tot['finished']} | NOT FINISHED: {tot['not_finished']}")
        print(f"AVG RESPONSE TIME FN: {self._avg(tot['resp_fn_sum'], tot['resp_fn_cnt']):.4f} s | "
              f"FOG VEHICLE: {self._avg(tot['resp_fv_sum'], tot['resp_fv_cnt']):.4f} s")
        print(f"CONNECTED VEHICLES GOING LEFT: {tot['veh_left']} | RIGHT: {tot['veh_right']}")
        print(f"NEIGHBOUR LINKS (task vehicle -> neighbour <= 50 m) SAME DIRECTION: {tot['nb_same']} | "
              f"OPPOSITE: {tot['nb_opposite']} | AVG RELATIVE VELOCITY: "
              f"{self._avg(tot['nb_relvel_sum'], tot['nb_cnt']):.2f} m/s")
        print(f"(a link is counted once per task vehicle, so one vehicle near several task "
              f"vehicles appears several times; links can exceed the vehicle count)")
        print(f"DISTINCT VEHICLES THAT ARE A NEIGHBOUR OF SOME TASK VEHICLE: {tot['nb_distinct']} | "
              f"TASK VEHICLES WITH >= 1 NEIGHBOUR: {tot['tv_with_nb']} of {tot['task_vehicles']} | "
              f"AVG NEIGHBOURS PER TASK VEHICLE: {self._avg(tot['nb_cnt'], tot['task_vehicles']):.2f}")
        print("=" * 75)

    # ========================================================
    # SAVE CLOUD DATA
    # ========================================================
    def save_cloud_data(self, arrivalRate, task_vehicle_by_step,
                         idle_vehicle_by_step, range_vehicle_by_step):
        output_dir = self.results_dir
        os.makedirs(output_dir, exist_ok=True)

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(
            output_dir,
            f"Cloud_Fog_Data_ucb_fn{self.num_FNs}_lambda{int(arrivalRate)}_{timestamp}.xlsx"
        )

        # write_only = streams rows to disk -> very low memory for huge sheets
        wb = openpyxl.Workbook(write_only=True)

        ws_fn = wb.create_sheet("Fog_Nodes")
        ws_fn.append(["FN_ID", "Parent_Cloud", "X", "Y", "Coverage_Radius", "MIPS", "RAM"])
        for fn_id, info in self.cloud.fog_nodes.items():
            ws_fn.append([fn_id, info["parentId"], info["x"], info["y"],
                          info["coverageRadius"], info["mips"], info["ram"]])

        ws_vehicle = SplitSheet(wb, "Vehicle_Data")
        ws_vehicle.append(["Time", "FN_ID", "Vehicle_ID", "X", "Y", "Speed", "Distance"])
        for vehicle_id, records in self.cloud.vehicle_data.items():
            for r in records:
                ws_vehicle.append([r["time"], r["fogNode"], vehicle_id, r["x"],
                                   r["y"], r["speed"], r["distance"]])

        ws_task = SplitSheet(wb, "Task_Data")
        ws_task.append(["Time", "FN_ID", "Vehicle_ID", "CPU_MIPS", "Data_MB", "Deadline", "Speed"])
        for vehicle_id, records in self.cloud.task_data.items():
            for r in records:
                ws_task.append([r["time"], r["fogNode"], vehicle_id, r["cpu"],
                                r["data"], r["deadline"], r["speed"]])

        ws_status = SplitSheet(wb, "FN_Vehicle_Status")
        ws_status.append(["Time", "FN_ID", "Vehicles_In_Range", "Connected_Vehicles",
                          "Task_Vehicles", "Idle_Vehicles", "Range_Vehicle_IDs",
                          "Connected_Vehicle_IDs", "Task_Vehicle_IDs", "Idle_Vehicle_IDs"])
        for step in range(self.timeSlots):
            for fn in self.FNs:
                range_ids = range_vehicle_by_step.get(step, {}).get(fn.id, [])
                connected_ids = fn.AvailVehs[step]
                task_ids = task_vehicle_by_step.get(step, {}).get(fn.id, [])
                idle_ids = idle_vehicle_by_step.get(step, {}).get(fn.id, [])
                ws_status.append([
                    step, fn.id, len(range_ids), len(connected_ids),
                    len(task_ids), len(idle_ids),
                    ",".join(str(v) for v in range_ids),
                    ",".join(str(v) for v in connected_ids),
                    ",".join(str(v) for v in task_ids),
                    ",".join(str(v) for v in idle_ids),
                ])

        ws_topology = wb.create_sheet("FN_Topology")
        ws_topology.append(["FN_ID", "Connected_FNs"])
        for fn_id, neighbours in self.logicalTopology.items():
            ws_topology.append([fn_id, ",".join(str(x) for x in neighbours)])

        ws_energy = wb.create_sheet("FN_Energy_Service")
        ws_energy.append(["FN_ID", "EnergyConsumed", "ServiceTime_sec"])
        for fn in self.FNs:
            ws_energy.append([fn.id, fn.energyConsumed, fn.serviceTime])

        ws_match = SplitSheet(wb, "Task_Matching")
        ws_match.append(["Time", "FN_ID", "Vehicle_ID", "Matched_To",
                          "Matched_To_ID", "ResponseTime", "WaitingTime",
                          "TotalResponseTime", "Deadline", "DeadlineMet"])
        for row in self.matching_log:
            ws_match.append(row)

        ws_ucb = wb.create_sheet("UCB_Selections")
        ws_ucb.append(["Timeslot_1based", "FN_ID", "Task_Vehicle_ID",
                       "Selected_Fog_Vehicle_ID", "Arm_Pulls_Before", "Mean_Reward_Before",
                       "UCB_Score_At_Selection", "Expected_Response_s",
                       "Observed_Response_s", "Deadline_s", "Observed_Reward", "Deadline_Met"])
        for row in self.ucb_selection_log:
            ws_ucb.append(row)

        ws_arms = wb.create_sheet("UCB_Arm_Stats")
        ws_arms.append(["FN_ID", "Fog_Vehicle_ID", "Number_Selections", "Mean_Reward"])
        for (fn_id, fog_vid), stats_arm in sorted(self.ucb_arms.items()):
            ws_arms.append([fn_id, fog_vid, stats_arm["pulls"], round(stats_arm["mean"], 6)])

        ws_summary = wb.create_sheet("Matching_Summary")
        ws_summary.append(["Metric", "Value"])
        ws_summary.append(["Matching algorithm", "UCB1 (online learning; one-to-one fog assignment)"])
        ws_summary.append(["Expected total vehicles (lambda x T)", self.expected_total_vehicles])
        ws_summary.append(["Total vehicles arrived (generated)", self._cum_arrived])
        ws_summary.append(["Total vehicles (unique, entered SUMO)", len(self.arrived_unique)])
        ws_summary.append(["Vehicles still waiting to enter the road at the end",
                           self._cum_arrived - len(self.arrived_unique)])
        ws_summary.append(["Vehicles defined in route file", self.route_vehicle_count])
        ws_summary.append(["Timeslots whose arrivals differ from plan (lambda every slot)",
                           sum(1 for st in range(self.timeSlots)
                               if self.arrivals_by_step.get(st, 0) != self.expected_arrivals(st))])
        ws_summary.append(["Vehicles connected to an FN", len(self.covered_unique)])
        ws_summary.append(["Vehicles never connected to an FN",
                           len(self.arrived_unique) - len(self.covered_unique)])
        n_task_veh, n_fog_veh, n_never = self.vehicle_role_totals()
        ws_summary.append(["Total task vehicles", n_task_veh])
        ws_summary.append(["Total fog (idle) vehicles", n_fog_veh])
        ws_summary.append(["Task vehicles never reaching an FN", n_never])
        ws_summary.append(["Tasks submitted", len(self.submitted_numeric)])
        ws_summary.append(["Not finished (violations + never covered)",
                           self.TotalDeadlineViolations + n_never])
        ws_summary.append(["Tasks offloaded to fog vehicle", self.TotalTasksOffloadedToFog])
        ws_summary.append(["UCB exploration parameter (c)", self.ucb_exploration])
        ws_summary.append(["UCB candidate pairs checked", self.ucb_candidate_pairs])
        ws_summary.append(["UCB feasible candidate pairs", self.ucb_feasible_pairs])
        ws_summary.append(["UCB overflow tasks falling back to FN", self.ucb_fn_fallbacks])
        ws_summary.append(["UCB assignments with observed reward", len(self.ucb_selection_log)])
        ws_summary.append(["Tasks executed at FN", self.TotalTasksAtFN])
        ws_summary.append(["Tasks finished within deadline", self.TotalTasksFinished])
        ws_summary.append(["Deadline violations", self.TotalDeadlineViolations])
        ws_summary.append(["Total response time (sum)", self.TotalResponseTime])
        ws_summary.append(["Total waiting time (sum)", self.TotalWaitingTime])
        ws_summary.append(["Total FN energy (all FNs)",
                           sum(fn.energyConsumed for fn in self.FNs)])

        # Matching summary at slot 1, 20, 40, ... 300 (cumulative values).
        ws_sum2 = wb.create_sheet("Matching_Summary_By_Slot", wb.index(ws_summary) + 1)
        ws_sum2.append(["Timeslot_(1-based)", "Vehicles_Arrived_This_Slot",
                        "Expected total vehicles (lambda x T)",
                        "Total vehicles arrived (cumulative)",
                        "Vehicles entered the road (actual)",
                        "Vehicles waiting to enter the road",
                        "Vehicles defined in route file",
                        "Vehicles connected to an FN",
                        "Vehicles never connected to an FN",
                        "Total task vehicles", "Total fog (idle) vehicles",
                        "Task vehicles never reaching an FN", "Tasks submitted",
                        "Not finished (violations + never covered)",
                        "Tasks offloaded to fog vehicle", "Tasks executed at FN",
                        "Tasks finished within deadline", "Deadline violations",
                        "Total response time (sum)", "Total waiting time (sum)",
                        "Total FN energy (all FNs)"])
        for row in self.summary_snapshots:
            ws_sum2.append(row)

        ws_nb = SplitSheet(wb, "Task_Neighbours")
        ws_nb.append(["Timeslot", "FN_ID", "TaskVehicle_ID", "TV_Speed",
                       "TV_Heading_deg", "TV_Direction", "TV_Side",
                       "Neighbour_ID", "Neighbour_Role", "Neighbour_Speed",
                       "Neighbour_Heading_deg", "Neighbour_Direction", "Neighbour_Side",
                       "Distance_m", "Relative_Direction", "Relative_Velocity",
                       "Connection_Time_s"])
        for row in self.neighbour_log:
            ws_nb.append(row)

        # Per-timeslot output list (notes), all FNs.
        headers = ["Total_Vehicles_Connected", "Fog_Vehicles", "Task_Vehicles",
                   "New_Tasks_Submitted",
                   "Tasks_Executed_In_FN", "Tasks_On_Fog_Vehicles",
                   "FN_Energy_Consumption", "Finished_Within_Deadline",
                   "Not_Finished", "Avg_Response_Time_FN",
                   "Avg_Response_Time_FogVehicle",
                   "Vehicles_Going_LEFT", "Vehicles_Going_RIGHT",
                   "Neighbour_Links_Same_Direction", "Neighbour_Links_Opposite_Direction",
                   "Avg_Relative_Velocity", "Distinct_Neighbour_Vehicles",
                   "Task_Vehicles_With_Neighbour", "Avg_Neighbours_Per_Task_Vehicle"]

        def stats_row(s):
            return [s["connected"], s["fog_vehicles"], s["task_vehicles"], s["new_tasks"],
                    s["fn_tasks"], s["fv_tasks"], round(s["energy"], 4),
                    s["finished"], s["not_finished"],
                    round(self._avg(s["resp_fn_sum"], s["resp_fn_cnt"]), 5),
                    round(self._avg(s["resp_fv_sum"], s["resp_fv_cnt"]), 5),
                    s["veh_left"], s["veh_right"], s["nb_same"], s["nb_opposite"],
                    round(self._avg(s["nb_relvel_sum"], s["nb_cnt"]), 3),
                    s["nb_distinct"], s["tv_with_nb"],
                    round(self._avg(s["nb_cnt"], s["task_vehicles"]), 3)]

        ws_slot = wb.create_sheet("Timeslot_Summary")
        ws_slot.append(["Timeslot", "Vehicles_Arrived_This_Slot",
                        "Cumulative_Total_Vehicles", "Vehicles_In_SUMO",
                        "Beyond_500m_Served_By_Nearest_FN"] + headers)
        for step in range(self.timeSlots):
            ws_slot.append([step,
                            self.arrivals_by_step.get(step, 0),
                            self.cum_arrivals_by_step.get(step, 0),
                            self.in_sumo_by_step.get(step, 0),
                            self.not_covered_by_step.get(step, 0)]
                           + stats_row(self.slot_totals(step)))

        ws_slot_fn = wb.create_sheet("Timeslot_Summary_Per_FN")
        ws_slot_fn.append(["Timeslot", "FN_ID"] + headers)
        for step in range(self.timeSlots):
            for fn in self.FNs:
                ws_slot_fn.append([step, fn.id] + stats_row(self._slot(step, fn.id)))

        # Report only at slots 1, 20, 40, ... 300 (1-based), totals over all FNs.
        ws_rep = wb.create_sheet(f"Report_Every_{self.report_interval}s")
        ws_rep.append(["Timeslot_(1-based)", "Vehicles_Arrived_This_Slot",
                       "Cumulative_Total_Vehicles", "Vehicles_In_SUMO",
                       "Beyond_500m_Served_By_Nearest_FN"] + headers)
        for step in range(self.timeSlots):
            if self.is_report_slot(step):
                ws_rep.append([step + 1,
                               self.arrivals_by_step.get(step, 0),
                               self.cum_arrivals_by_step.get(step, 0),
                               self.in_sumo_by_step.get(step, 0),
                               self.not_covered_by_step.get(step, 0)]
                              + stats_row(self.slot_totals(step)))

        # Left/right + same/opposite counts for every task vehicle every slot.
        ws_dir = SplitSheet(wb, "TV_Direction_Counts")
        ws_dir.append(["Timeslot", "FN_ID", "TaskVehicle_ID", "TV_Side",
                       "Neighbours_Total", "Neighbours_Same_Direction",
                       "Neighbours_Opposite_Direction", "Neighbours_Going_LEFT",
                       "Neighbours_Going_RIGHT", "Idle_Neighbours",
                       "Avg_Relative_Velocity"])
        for row in self.direction_log:
            ws_dir.append(row)

        try:
            wb.save(output_file)
        except PermissionError:
            print("\n" + "=" * 60 + "\nEXCEL PERMISSION ERROR\n" + "=" * 60)
            print("Close Excel/WPS and run again.\nThe simulation itself completed.")
            print("=" * 60)
            return
        except Exception as e:
            import traceback
            print("\n" + "=" * 60 + "\nEXCEL SAVE FAILED\n" + "=" * 60)
            traceback.print_exc()
            print("=" * 60)
            return

        print("\n" + "=" * 60 + "\nCLOUD DATA SAVED\n" + "=" * 60)
        print("File:", output_file)
        print("\nSheets:\n1. Fog_Nodes\n2. Vehicle_Data\n3. Task_Data\n"
              "4. FN_Vehicle_Status\n5. FN_Topology\n6. FN_Energy_Service\n"
              "7. Task_Matching\n8. Matching_Summary\n9. Task_Neighbours\n"
              "10. Timeslot_Summary\n11. Timeslot_Summary_Per_FN\n"
              f"12. Report_Every_{self.report_interval}s\n13. TV_Direction_Counts\n"
              "14. Matching_Summary_By_Slot (after Matching_Summary)\n"
              "15. UCB_Selections\n16. UCB_Arm_Stats")
        print("=" * 60)

    # ========================================================
    # BA TOPOLOGY
    # ========================================================
    def build_BA_topology(self, FNs):
        print("Connecting Fog Nodes using BA model...")
        if len(FNs) < self.m0:
            return

        for g in FNs:
            self.logicalTopology[g.id] = []

        for i in range(self.m0):
            for j in range(i + 1, self.m0):
                self.connect_gateways(FNs[i], FNs[j])

        for i in range(self.m0, len(FNs)):
            new_gw = FNs[i]
            for _ in range(self.m):
                selected = self.select_by_degree(FNs[:i])
                self.connect_gateways(new_gw, selected)

    def select_by_degree(self, existing):
        total_degree = sum(len(self.logicalTopology[g.id]) for g in existing)
        if total_degree == 0:
            return random.choice(existing)
        r = random.uniform(0, total_degree)
        cumulative = 0
        for g in existing:
            cumulative += len(self.logicalTopology[g.id])
            if r <= cumulative:
                return g
        return existing[-1]

    def connect_gateways(self, a, b):
        if b.id not in self.logicalTopology[a.id]:
            self.logicalTopology[a.id].append(b.id)
        if a.id not in self.logicalTopology[b.id]:
            self.logicalTopology[b.id].append(a.id)


# ============================================================
# MAIN
# ============================================================
if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Run shared D:\\Input SUMO files with UCB1 task offloading.")
    parser.add_argument("--fn", type=int, choices=(10, 20, 30), required=True,
                        help="Number of fog nodes")
    parser.add_argument("--lambda", type=int, choices=(5, 10), required=True,
                        dest="arrival_rate", help="Fixed arrivals per second")
    args = parser.parse_args()

    output_dir = os.path.join(OUTPUT_ROOT, f"fn_{args.fn}")
    print("\n" + "=" * 60)
    print("UCB ALGORITHM - VEHICULAR FOG SIMULATION")
    print("=" * 60)
    print("Input folder:", INPUT_DIR)
    print("SUMO configuration:", os.path.join(
        INPUT_DIR, f"Simulation{args.arrival_rate}.sumocfg"))
    print("Arrival rate:", args.arrival_rate, "vehicles/second")
    print("Simulation duration: 300 seconds (300 x 1s slots)")
    print("Scheduled vehicles:", args.arrival_rate * 300)
    print("Fog nodes:", args.fn)
    print("Results folder:", output_dir)
    print("=" * 60)

    simulation = UCBMatching(args.arrival_rate, args.fn)


