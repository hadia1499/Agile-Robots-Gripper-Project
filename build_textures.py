#!/usr/bin/env python3
# build_textures.py - procedural PNG textures for the MuJoCo scene (MIT)
import os, numpy as np
from PIL import Image
TEX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mujoco_sim", "textures")
os.makedirs(TEX, exist_ok=True)
rng = np.random.default_rng(7)

def save(arr, name):
    Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)).save(os.path.join(TEX, name))

# wood table: warm bands + grain noise
H = W = 512
y = np.linspace(0, 1, H)[:, None]
bands = (0.5 + 0.5*np.sin(2*np.pi*y*6 + 0.6*np.sin(2*np.pi*y*23)))
grain = rng.normal(0, 0.04, (H, W))
wood = np.zeros((H, W, 3))
wood[..., 0] = 150 + 60*bands + 255*grain
wood[..., 1] = 95 + 45*bands + 255*grain
wood[..., 2] = 55 + 25*bands + 255*grain
save(wood, "wood.png")

# brushed metal for the mount
base = 180 + rng.normal(0, 6, (H, W))
streak = np.tile(rng.normal(0, 10, (1, W)), (H, 1))
metal = np.repeat((base + streak)[..., None], 3, axis=2)
save(metal, "metal.png")

# soft rubber pad texture (dark, fine speckle)
pad = 40 + rng.normal(0, 8, (H, W, 3)); pad[..., 0] += 8
save(pad, "rubber.png")
print("textures:", os.listdir(TEX))
