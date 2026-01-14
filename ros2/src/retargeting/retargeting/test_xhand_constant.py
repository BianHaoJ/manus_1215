import time

from xhand_without_sim import XHandController


def main():
    """
    固定关节角度测试：不使用手套数据，直接给一组常数，看机械手是否抖动
    """
    controller = XHandController(
        process=False,
        is_left=True,          
        use_gcan=True,         
        gcan_device_index=0,
        gcan_can_index=0,
        gcan_so_path=None,
        reverse_direction=False,
    )

    if not controller.hardware_connected:
        print("硬件未连接，退出测试")
        return

    # 固定关节值：0~1 之间
    # 顺序: [小指, 无名指, 中指, 食指, 拇指屈曲, 拇指内外展]
    fixed_joints = [0.5, 0.5, 0.5, 0.5, 0.5, 0.5]

    print("开始发送固定关节命令，按 Ctrl+C 结束")

    try:
        while True:
            print(f"[TEST] Constant joints: {fixed_joints}")
            ok = controller.send_to_hardware(fixed_joints)
            if not ok:
                print("发送失败，退出")
                break
            time.sleep(0.1)  # 约 10Hz
    except KeyboardInterrupt:
        print("停止固定值测试")
    finally:
        controller.disconnect()


if __name__ == "__main__":
    main()


