import itertools, json, math, time
import numpy as np
from PIL import Image
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.stringmsg_pb2 import StringMsg

WORLD, N, SIZE, ZMAX = "swarm_world", 513, 1000.0, 100.0
HM = np.asarray(Image.open("models/terrain/terrain.png").convert("L"), float) / 255 * ZMAX

TX_DBM, L0, EXP, NOISE_DBM = 20.0, 40.0, 2.7, -90.0
BLOCK_DB, EXTRA_DB_PER_M = 25.0, 0.15
ANT_OFFSET = {"tower": 15.0}

def ground(x, y):
    c = int(round(min(max((x / SIZE + 0.5) * (N - 1), 0), N - 1)))
    r = int(round(min(max((0.5 - y / SIZE) * (N - 1), 0), N - 1)))
    return HM[r, c]

def rssi(a, b):
    d = max(np.linalg.norm(b - a), 1.0)
    loss = L0 + 10 * EXP * math.log10(d)
    pts = a + np.outer(np.linspace(0, 1, 80), b - a)
    clearance = pts[:, 2] - np.array([ground(p[0], p[1]) for p in pts])
    if clearance.min() < 0:
        loss += BLOCK_DB + EXTRA_DB_PER_M * -clearance.min()
    return TX_DBM - loss

poses = {}
def on_poses(msg):
    for p in msg.pose:
        if p.name == "tower" or p.name.startswith("drone_"):
            z = p.position.z + ANT_OFFSET.get(p.name, 0.0)
            poses[p.name] = np.array([p.position.x, p.position.y, z])

node = Node()
node.subscribe(Pose_V, f"/world/{WORLD}/pose/info", on_poses)
pub = node.advertise("/swarm/links", StringMsg)

while True:
    time.sleep(0.2)
    links = {}
    for a, b in itertools.combinations(sorted(poses), 2):
        r = rssi(poses[a], poses[b])
        snr = r - NOISE_DBM
        links[f"{a}|{b}"] = {"rssi_dbm": round(r, 1),
                             "quality": round(min(max((snr - 5) / 25, 0), 1), 2),
                             "up": bool(snr > 10)}
    out = StringMsg(); out.data = json.dumps(links); pub.publish(out)
