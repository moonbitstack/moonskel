import math


def two_bone_ik_2d(l1: float, l2: float, tx: float, ty: float) -> tuple[float, float, float, float]:
    d = math.hypot(tx, ty)
    d = max(abs(l1 - l2) + 1e-6, min(l1 + l2 - 1e-6, d))
    cos_a = max(-1.0, min(1.0, (l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)))
    base_ang = math.atan2(ty, tx)
    a1 = base_ang - math.acos(cos_a)
    jx = l1 * math.cos(a1)
    jy = l1 * math.sin(a1)
    ex = jx + l2 * math.cos(base_ang + math.acos(max(-1.0, min(1.0, (l2 * l2 + d * d - l1 * l1) / (2.0 * l2 * d)))))
    ey = jy + l2 * math.sin(base_ang + math.acos(max(-1.0, min(1.0, (l2 * l2 + d * d - l1 * l1) / (2.0 * l2 * d)))))
    return jx, jy, ex, ey


def main() -> None:
    jx, jy, ex, ey = two_bone_ik_2d(3.0, 4.0, 5.0, 0.0)
    print(f"2-bone IK (3,4 -> 5,0): joint=({jx:.6f},{jy:.6f}) end=({ex:.6f},{ey:.6f})")
    assert abs(ex - 5.0) < 1e-5 and abs(ey - 0.0) < 1e-5
    assert abs(math.hypot(jx, jy) - 3.0) < 1e-5
    assert abs(math.hypot(ex - jx, ey - jy) - 4.0) < 1e-5
    print("verify_skel_ref OK")


if __name__ == "__main__":
    main()
