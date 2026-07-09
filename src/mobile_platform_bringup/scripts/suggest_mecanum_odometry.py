#!/usr/bin/env python3
import argparse


def ratio(real_value, odom_value):
    if abs(odom_value) < 1e-9:
        raise ValueError("odom value must be non-zero")
    return real_value / odom_value


def main():
    parser = argparse.ArgumentParser(
        description="Suggest updated mecanum odometry parameters from measured tests")
    parser.add_argument("--current-radius", type=float, required=True, help="Current kinematics.wheels_radius")
    parser.add_argument(
        "--current-sum",
        type=float,
        required=True,
        help="Current kinematics.sum_of_robot_center_projection_on_X_Y_axis")
    parser.add_argument("--forward-odom", type=float, help="Forward odometry result, m")
    parser.add_argument("--forward-real", type=float, help="Measured real forward motion, m")
    parser.add_argument("--lateral-odom", type=float, help="Lateral odometry result, m")
    parser.add_argument("--lateral-real", type=float, help="Measured real lateral motion, m")
    parser.add_argument("--yaw-odom-deg", type=float, help="Yaw odometry result, deg")
    parser.add_argument("--yaw-real-deg", type=float, help="Measured real yaw, deg")
    args = parser.parse_args()

    radius_scales = []
    if args.forward_odom is not None or args.forward_real is not None:
        if args.forward_odom is None or args.forward_real is None:
            raise ValueError("forward-odom and forward-real must be provided together")
        radius_scales.append(("forward", ratio(args.forward_real, args.forward_odom)))
    if args.lateral_odom is not None or args.lateral_real is not None:
        if args.lateral_odom is None or args.lateral_real is None:
            raise ValueError("lateral-odom and lateral-real must be provided together")
        radius_scales.append(("lateral", ratio(abs(args.lateral_real), abs(args.lateral_odom))))

    print(f"current radius: {args.current_radius:.6f} m")
    print(f"current sum(Lx+Ly): {args.current_sum:.6f} m")

    suggested_radius = args.current_radius
    if radius_scales:
        avg_scale = sum(scale for _, scale in radius_scales) / len(radius_scales)
        suggested_radius = args.current_radius * avg_scale
        print()
        print("translation calibration:")
        for label, scale in radius_scales:
            print(f"  {label} scale = {scale:.6f}")
        print(f"  suggested wheels_radius = {suggested_radius:.6f} m")
    else:
        print()
        print("translation calibration: skipped")

    if args.yaw_odom_deg is not None or args.yaw_real_deg is not None:
        if args.yaw_odom_deg is None or args.yaw_real_deg is None:
            raise ValueError("yaw-odom-deg and yaw-real-deg must be provided together")
        yaw_scale = ratio(abs(args.yaw_real_deg), abs(args.yaw_odom_deg))
        suggested_sum = args.current_sum / yaw_scale
        print()
        print("rotation calibration:")
        print(f"  yaw scale = {yaw_scale:.6f}")
        print(f"  suggested sum(Lx+Ly) = {suggested_sum:.6f} m")
    else:
        print()
        print("rotation calibration: skipped")

    if len(radius_scales) == 2:
        forward_scale = radius_scales[0][1]
        lateral_scale = radius_scales[1][1]
        mismatch = abs(forward_scale - lateral_scale) / max(abs(forward_scale), abs(lateral_scale))
        print()
        print("consistency check:")
        print(f"  forward vs lateral mismatch = {mismatch * 100.0:.2f}%")
        if mismatch > 0.10:
            print("  warning: forward and lateral scaling differ noticeably.")
            print("  likely causes: wheel slip, wrong roller geometry, or incorrect wheel ordering/signs.")


if __name__ == "__main__":
    main()
