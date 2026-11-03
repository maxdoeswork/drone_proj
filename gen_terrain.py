import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter

N, SIZE, ZMAX = 513, 1000.0, 100.0
rng = np.random.default_rng(7)
fy, fx = np.mgrid[0:N, 0:N] / (N - 1)

def noise(sigma):
    n = gaussian_filter(rng.standard_normal((N, N)), sigma)
    return (n - n.min()) / (n.max() - n.min())

plains    = 0.30 + 0.04 * noise(25)
mask      = np.clip((fx - 0.55) / 0.25, 0, 1)
ridges    = 1 - np.abs(2 * noise(12) - 1)
h         = plains + mask**1.5 * (0.15 + 0.55 * ridges) + 0.01 * noise(3)

WATER = 0.22
river_x = 0.30 + 0.08 * np.sin(2 * np.pi * fy * 1.5)
channel = np.exp(-((fx - river_x) / 0.03) ** 2)
h = h * (1 - channel) + (WATER - 0.03) * channel

hmin, hmax = h.min(), h.max()
h = (h - hmin) / (hmax - hmin)
Image.fromarray((h * 255).astype(np.uint8)).save("models/terrain/terrain.png")

water_z = (WATER - hmin) / (hmax - hmin) * ZMAX
tx, ty = 0.47, 0.50
tower_ground = h[int(ty * (N - 1)), int(tx * (N - 1))] * ZMAX
print(f"water surface z = {water_z:.2f} m")
print(f"tower world xy = ({(tx-.5)*SIZE:.0f}, {(.5-ty)*SIZE:.0f}), ground z = {tower_ground:.2f} m")
