<!--
 * @Date: 2025-04-15 14:48:49
 * @LastEditTime: 2025-06-18 16:01:59
 * @LastEditors: wangwenshuai
 * @description:
-->
# 教程：实现串口通信，获取差分GPS数据

## 1.复制src/drivers/distance_sensor里的“tfmini”到src/drivers目录下，并改名为uart。

## 2.修改文件名。

把所有tfmini都替换成uart。

## 3.修改CMakeLists.txt，Kconfig和module.yaml文件

做一些简单的名称替换就行。

## 4. 新建msg
* 在msg目录下新添加rtk_gps.msg。内容如下：
![alt text](image.png)
* 在msg目录下的CMakeLists.txt中添加rtk_gps.msg，这样编译时会自动包含rtk_gps.msg，并在 build/matek_h743_default/uORB/topics路径下生成rtk_gps.h，后续可以引用"#include <uORB/topics/rtk_gps.h>"来使用里面的结构体。

## 5.修改代码
>> UART.cpp（部分修改）\
定义了一个UART类。这个类实现了串口的初始化、串口数据的接收和解析、在MavLink控制台打印数据等，我们主要修改类的构造函数，init函数和**collect函数**。
>>* 构造函数和init函数主要做减法。tfmini里包含传感器的一些固有参数，我们把这些无关紧要的全部删了，只保留设备路径（串口几）就行。
>>* collect函数：把解析函数替换成我们自己写的。定义一个rtk_gps.h里结构体的实例用于存储解析后的数据。

>> uart_main.cpp（基本不需要修改）\
这个文件的关键函数就是uart_main。这个函数是一个 命令行接口（CLI）的入口函数，用于处理用户通过命令行输入的参数和命令，并调用相应的功能函数（如启动、停止、查询状态、打印数据等）。我们在控制台输入的参数就是根据这里来命名的。可以自定义参数和命令。\
uart start -d /dev/ttyS1  指定设备路径\
uart start  使用默认的设备路径\
uart status  查询串口状态\
uart print_my_info  打印自己想看的数据\
这个文件里定义了一个uart类，类里面定义了**指向UART对象的指针**，如此一来就可以使用UART.cpp里面的函数了。

>> uart_parser.cpp（全部重写）\
这个文件负责对串口数据进行解析，主要思路：对收到的单个字节进行判断，如果是"$"（NEMA标准的帧头）,就把接下来的字节全部存储到buf里，直到字节为"\n"或者"\r"（表明已经到了帧尾）。如此一来，buf里就存储了完整的一帧数据。接下来就依靠强大的deepseek就行了。

## 6.加入编译
打开boards/matek/h743目录下的default.px4board文件，添加“CONFIG_DRIVERS_UART=y”即可。
这个路径由我们所使用的飞控决定，找到对应飞控的.px4board文件即可。

## 遇到的错误
### 1.死活收不到数据
结果是因为飞控上的串口是按0,1,2,……依次分配串口号的，而串口0被占用了，所以应该从串口1开始分配，而我写成了"/dev/ttyS0"
### 2.收到180个字节后不再接收数据
原因是我在解析函数里误把指针变量赋值为0了。正确写法：“*parserbuf_index = 0”,而我写成了：“parserbuf_index = 0”
### 3.修改了GPS的频率，但是这边接收到一直是1hz。
原因是用串口和用USB配置GPS是独立的。

## 注意事项



