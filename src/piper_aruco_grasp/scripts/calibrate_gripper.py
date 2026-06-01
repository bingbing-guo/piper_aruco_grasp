#!/usr/bin/env python3

import argparse
import sys
import time

from pyAgxArm import AgxArmFactory, NeroFW, PiperFW, create_agx_arm_config

from agx_arm_ctrl.effector import AgxGripperWrapper


def format_status(status) -> str:
    if status is None:
        return "None"
    return (
        f"width={status.width:.4f}m "
        f"force={status.force:.3f}N "
        f"enable_status={status.driver_enable_status} "
        f"homing_status={status.homing_status} "
        f"error_status={status.driver_error_status}"
    )


def format_raw_status(raw_status) -> str:
    if raw_status is None:
        return "None"
    mode = getattr(raw_status.msg, "mode", "unknown")
    return (
        f"mode={mode} "
        f"value={raw_status.msg.value:.4f} "
        f"force={raw_status.msg.force:.3f} "
        f"enable_status={raw_status.msg.foc_status.driver_enable_status} "
        f"homing_status={raw_status.msg.foc_status.homing_status}"
    )


def wait_for_status(gripper, timeout: float = 5.0, poll_interval: float = 0.2):
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        status = gripper.get_status()
        if status is not None:
            return status
        time.sleep(poll_interval)
    return None


def wait_until_disabled(gripper, timeout: float = 5.0, poll_interval: float = 0.2) -> bool:
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        status = gripper.get_status()
        if status is not None and not status.driver_enable_status:
            return True
        time.sleep(poll_interval)
    return False


def build_arm(can_port: str, arm_type: str):
    config = create_agx_arm_config(robot=arm_type, comm="can", channel=can_port)
    arm = AgxArmFactory.create_arm(config)
    arm.connect()

    firmware = None
    start_time = time.time()
    while time.time() - start_time < 5.0:
      firmware = arm.get_firmware()
      if firmware:
        break
      time.sleep(0.01)

    if firmware is None:
      raise RuntimeError("无法读取机械臂固件版本，请检查 CAN 连接")

    current_version = firmware["software_version"]
    firmware_version = PiperFW.DEFAULT
    if "piper" in arm_type:
      if current_version > "S-V1.8-2" and current_version < "S-V1.8-8":
        firmware_version = PiperFW.V183
      elif current_version >= "S-V1.8-8":
        firmware_version = PiperFW.V188
    elif "nero" in arm_type:
      if current_version == "1.11":
        firmware_version = NeroFW.V111
      elif current_version >= "1.12":
        firmware_version = NeroFW.V112

    if firmware_version != PiperFW.DEFAULT:
      arm.disconnect()
      config = create_agx_arm_config(
        robot=arm_type,
        comm="can",
        channel=can_port,
        firmeware_version=firmware_version,
      )
      arm = AgxArmFactory.create_arm(config)
      arm.connect()

    return arm, current_version


def main():
    parser = argparse.ArgumentParser(description="AgileX 夹爪回零/标定工具")
    parser.add_argument("--can-port", default="can0")
    parser.add_argument("--arm-type", default="piper")
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument(
      "--max-range",
      type=float,
      default=0.1,
      choices=[0.0, 0.07, 0.1],
      help="夹爪最大行程配置，只支持 0 / 0.07 / 0.1 米，Piper 夹爪通常用 0.1",
    )
    parser.add_argument(
      "--teaching-range-per",
      type=int,
      default=100,
      help="示教范围百分比，官方范围 [100, 200]",
    )
    parser.add_argument(
      "--teaching-friction",
      type=int,
      default=1,
      help="示教摩擦参数，官方范围 [1, 10]",
    )
    parser.add_argument(
      "--skip-manual-confirm",
      action="store_true",
      help="跳过人工确认，适合已手动把夹爪压到闭合零位后再运行",
    )
    args = parser.parse_args()

    arm = None
    try:
      arm, firmware = build_arm(args.can_port, args.arm_type)
      print(f"已连接机械臂，固件版本: {firmware}")

      gripper = AgxGripperWrapper(arm)
      if not gripper.initialize():
        raise RuntimeError("夹爪初始化失败")

      before_status = wait_for_status(gripper, timeout=5.0)
      print(f"当前夹爪状态: {format_status(before_status)}")
      print(f"当前底层状态: {format_raw_status(gripper._effector.get_gripper_status())}")

      print("1/4 禁用夹爪驱动...")
      gripper.disable()
      if not wait_until_disabled(gripper, timeout=args.timeout):
        raise RuntimeError(
          "夹爪禁用超时，请确认夹爪驱动是否正常响应、can0 是否被其他程序占用，"
          "或者先检查 /feedback/gripper_status 是否持续更新。"
        )
      print(f"禁用后状态: {format_status(gripper.get_status())}")
      print(f"禁用后底层状态: {format_raw_status(gripper._effector.get_gripper_status())}")

      teaching_param = None
      print(
        f"2/4 设置示教参数: teaching_range_per={args.teaching_range_per} "
        f"teaching_friction={args.teaching_friction}"
      )
      attempted_ranges = set()
      for max_range in [args.max_range, 0.07, 0.1]:
        if max_range in attempted_ranges:
          continue
        attempted_ranges.add(max_range)
        print(f"  尝试 max_range={max_range:.2f}m ...")
        if gripper.set_teaching_param(
          teaching_range_per=args.teaching_range_per,
          max_range_config=max_range,
          teaching_friction=args.teaching_friction,
          timeout=max(args.timeout, 2.0),
        ):
          teaching_param = gripper.get_teaching_param(timeout=args.timeout)
          if teaching_param is not None:
            print(
              "  示教参数已生效: "
              f"max_range={teaching_param.max_range_config:.3f}m "
              f"teaching_range_per={teaching_param.teaching_range_per} "
              f"teaching_friction={teaching_param.teaching_friction}"
            )
          else:
            print("  已收到设置结果，但暂未读到回读")
          break
        else:
          print("  该参数组合未生效")

      if teaching_param is None:
        print("  示教参数设置未成功，但将继续尝试回零/标定")

      print("3/4 请手动把夹爪挤压到完全闭合的机械零位")
      if not args.skip_manual_confirm:
        input("确认已经手动压到零位后，按回车开始发送回零指令...")
      else:
        print("已跳过人工确认，请确保夹爪当前确实处于闭合零位")

      print("4/4 开始执行夹爪回零/标定...")
      success = gripper.calibrate(timeout=args.timeout)
      if not success:
        raise RuntimeError(
          "夹爪回零/标定失败。最常见原因是没有先手动把夹爪压到闭合零位，"
          "或 agx_arm_ctrl_single 仍在占用 can0。"
        )

      time.sleep(1.0)
      status = gripper.get_status()
      if status is not None:
        print(f"标定完成后状态: {format_status(status)}")
        if not status.homing_status:
          raise RuntimeError("夹爪返回了成功，但 homing_status 仍为 false")
      else:
        print("标定调用已返回成功，但暂时未读到夹爪状态")

      return 0
    except Exception as exc:
      print(f"[calibrate_gripper] 失败: {exc}", file=sys.stderr)
      return 1
    finally:
      if arm is not None:
        try:
          arm.disconnect()
        except Exception:
          pass


if __name__ == "__main__":
    raise SystemExit(main())
