把"libECanVci.so.1、libusb.so、libusb-1.0.so"拷到"/usr/lib"目录下


切换root用户

切换目录到"./test"。
编译测试程序"make"－注：此步骤可选，"./test"目录下已经有编译的好的。
运行测试程序"./test"。



如果要永久赋予普通用户操作USBCAN设备的权限，需要修改udev配置，增加文件：/etc/udev/rules.d/70-GCusbcan.rules，内容如下：
	SUBSYSTEMS=="usb", ATTRS{idVendor}=="0c66", ATTRS{idProduct}=="000c", GROUP="users", MODE="0666"

	重新加载udev规则后插拔设备即可应用新权限：
	# udevadm control --reload

