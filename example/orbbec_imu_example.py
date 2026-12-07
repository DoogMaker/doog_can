
# ******************************************************************************
#  pyorbbecsdk 初级示例 07 — IMU 数据流
#
#  本示例将介绍：
#    1. 如何启用加速度计（ACCEL）和陀螺仪（GYRO）传感器
#    2. 如何读取 IMU 帧中的时间戳、温度和三轴数据
#    3. 如何实时显示加速度（m/s^2）和角速度（rad/s）数据
#
#  按键：ESC 或 'q' 退出
#
#  设备要求：支持 ACCEL/GYRO 的设备
#
#  运行方式：
#    python examples/beginner/07_imu.py
# ******************************************************************************
import cv2
from pyorbbecsdk import (
    Config,
    Context,
    OBError,  # type: ignore
    OBFrameAggregateOutputMode,
    OBFrameType,
    OBSensorType,
    Pipeline,
)

ESC_KEY = 27


def print_imu_value(value, frame_index, timestamp_us, temperature, frame_type, unit_str):
    """按照格式打印 IMU 帧中的索引、时间戳、温度和三轴数值。"""
    # 根据帧类型区分加速度计帧和陀螺仪帧。
    type_str = "ACCEL" if frame_type == OBFrameType.ACCEL_FRAME else "GYRO"

    print(f"frame index: {frame_index}")
    print(f"{type_str} Frame: ")
    print("{")
    print(f"  tsp = {timestamp_us}")
    print(f"  temperature = {temperature}")
    print(f"  {type_str}.x = {value.x}{unit_str}")
    print(f"  {type_str}.y = {value.y}{unit_str}")
    print(f"  {type_str}.z = {value.z}{unit_str}")
    print("}")
    print()


def main():
    # 创建设备上下文，并检查是否已连接设备。
    ctx = Context()
    device_list = ctx.query_devices()
    if device_list.get_count() == 0:
        print("Device Not Found! Please connect an Orbbec camera and try again.")
        return

    # Config 用于选择需要启用的数据流，Pipeline 用于启动和读取数据。
    config = Config()
    pipeline = Pipeline()
    device = pipeline.get_device()

    # 当前设备必须同时支持加速度计传感器和陀螺仪传感器。
    try:
        device.get_sensor(OBSensorType.ACCEL_SENSOR)
        device.get_sensor(OBSensorType.GYRO_SENSOR)
    except Exception as e:
        print(f"Device does not support Accel or Gyro sensor: {e}")
        return

    # 启用加速度计和陀螺仪数据流。
    config.enable_accel_stream()
    config.enable_gyro_stream()
    # FULL_FRAME_REQUIRE 表示需要完整的帧集合；可同时读取本轮的 ACCEL 和 GYRO 帧。
    config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
    try:
        pipeline.start(config)
    except OBError as e:
        print(f"Error: {e}")
        print("Please connect an Orbbec camera and try again.")
        return

    # 分别记录 ACCEL 和 GYRO 帧数量，用于限制终端打印频率。
    accel_count = 0
    gyro_count = 0

    print("IMU stream started. Press 'q' or ESC to exit.")
    print()

    while True:
        try:
            # 检查按键；ESC 或 q 会退出循环。
            key = cv2.waitKey(1)
            if key == ord("q") or key == ESC_KEY:
                break

            # 等待聚合后的帧数据，超时时间为 100 毫秒。
            frames = pipeline.wait_for_frames(100)
            if frames is None:
                continue

            # 从帧集合中读取加速度计数据；加速度单位为 m/s^2。
            accel_frame = frames.get_accel_frame()
            if accel_frame is not None:
                if accel_count % 50 == 0:  # 每 50 帧打印一次
                    print_imu_value(
                        accel_frame.get_value(),
                        accel_frame.get_index(),
                        accel_frame.get_timestamp_us(),
                        accel_frame.get_temperature(),
                        accel_frame.get_type(),
                        "m/s^2",
                    )
                accel_count += 1

            # 从帧集合中读取陀螺仪数据；角速度单位为 rad/s。
            gyro_frame = frames.get_gyro_frame()
            if gyro_frame is not None:
                if gyro_count % 50 == 0:  # 每 50 帧打印一次
                    print_imu_value(
                        gyro_frame.get_value(),
                        gyro_frame.get_index(),
                        gyro_frame.get_timestamp_us(),
                        gyro_frame.get_temperature(),
                        gyro_frame.get_type(),
                        "rad/s",
                    )
                gyro_count += 1

        except KeyboardInterrupt:
            break

    # 退出前停止数据流并释放 Pipeline 资源。
    pipeline.stop()


if __name__ == "__main__":
    main()
