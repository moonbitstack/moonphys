name = "moonbitstack/moonphys"

version = "0.4.0"

readme = "README.md"

repository = "https://github.com/moonbitstack/moonphys"

license = "Apache-2.0"

keywords = [
  "physics",
  "physics-engine",
  "rigid-body",
  "collision-detection",
  "collision",
  "2d",
  "3d",
  "deterministic",
  "ccd",
  "continuous-collision",
  "broadphase",
  "bvh",
  "narrowphase",
  "gjk",
  "contact",
  "impulse",
  "joint",
  "constraint",
  "raycast",
  "simulation",
  "rapier",
  "box2d",
  "bullet",
]

description = "Deterministic 2D/3D rigid-body physics engine with GJK/EPA, TGS/XPBD constraints, CCD, joints, queries, and opt-in WebGPU acceleration."

source = "src"

import {
  "moonbitstack/moonmath@0.6.2",
  "moonbitstack/moonstl@0.8.1",
  "moonbitstack/moonsync@0.4.1",
  "moonbitstack/moontile@0.3.0",
  "moonbitstack/moonvec@0.4.0",
}
