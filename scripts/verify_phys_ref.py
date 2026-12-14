def main() -> None:
    # 1. 1D elastic collision of equal-mass spheres (m1=m2=1, v1=2.0, v2=0.0, e=1.0)
    m1, m2 = 1.0, 1.0
    v1, v2 = 2.0, 0.0
    e = 1.0
    j = -(1.0 + e) * (v2 - v1) / (1.0 / m1 + 1.0 / m2)
    v1_after = v1 - j / m1
    v2_after = v2 + j / m2
    print(f"Elastic 1D: v1={v1_after:.6f} v2={v2_after:.6f}")
    assert abs(v1_after - 0.0) < 1e-9 and abs(v2_after - 2.0) < 1e-9

    # 2. Free-fall y0=5.0, g=-10.0, dt=1/60 for 60 steps (1.0s)
    y, vy = 5.0, 0.0
    dt = 1.0 / 60.0
    for _ in range(60):
        vy += -10.0 * dt
        y += vy * dt
    print(f"Free-fall 1s: y={y:.6f} vy={vy:.6f}")
    assert abs(vy - (-10.0)) < 1e-6
    print("verify_phys_ref OK")


if __name__ == "__main__":
    main()
