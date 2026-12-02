# <font style="color:rgb(36, 41, 46);">1 舵机通信协议</font>
<font style="color:rgb(36, 41, 46);">舵机使用WT-STS自定义协议，出厂时的串口默认配置，SMS舵机波特率默认为115200使用RS485总线通信，STS舵机默认波特率为1M使用TTL单总线通信，数据位 8，无校验，停止位 1；波特率可配置范围38400~1Mbps，默认通信地址（站号）为1。  
</font>[<font style="color:rgb(3, 102, 214);">WT-STS 自定义协议</font>](https://wit-motion.yuque.com/wumwnr/docs/ni25cxnm86qz9vzf)

# <font style="color:rgb(36, 41, 46);">2 舵机内存表定义</font>
<font style="color:rgb(36, 41, 46);">如果功能地址采用两个字节数的数据，低位字节在前面地址，高位字节在后面地址</font>

## <font style="color:rgb(36, 41, 46);">2.1 版本信息</font>
| **<font style="color:rgb(36, 41, 46);">地址DEC</font>** | **<font style="color:rgb(36, 41, 46);">地址HEX</font>** | **<font style="color:rgb(36, 41, 46);">功能名称</font>** | **<font style="color:rgb(36, 41, 46);">字节数</font>** | **<font style="color:rgb(36, 41, 46);">初始值</font>** | **<font style="color:rgb(36, 41, 46);">权限</font>** | **<font style="color:rgb(36, 41, 46);">取值范围</font>** | **<font style="color:rgb(36, 41, 46);">单位</font>** | **<font style="color:rgb(36, 41, 46);">说明</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">0x00</font> | <font style="color:rgb(36, 41, 46);">固件主版本号</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | | | |
| <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0x01</font> | <font style="color:rgb(36, 41, 46);">固件次版本号</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | | | |
| <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">0x02</font> | <font style="color:rgb(36, 41, 46);">END</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">只读</font> | | | <font style="color:rgb(36, 41, 46);">0表示小端存储结构</font> |
| <font style="color:rgb(36, 41, 46);">3</font> | <font style="color:rgb(36, 41, 46);">0x03</font> | <font style="color:rgb(36, 41, 46);">舵机主版本号</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | | | |
| <font style="color:rgb(36, 41, 46);">4</font> | <font style="color:rgb(36, 41, 46);">0x04</font> | <font style="color:rgb(36, 41, 46);">舵机次版本号</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | | | |


## <font style="color:rgb(36, 41, 46);">2.2 EPROM配置</font>
| **<font style="color:rgb(36, 41, 46);">地址DEC</font>** | **<font style="color:rgb(36, 41, 46);">地址HEX</font>** | **<font style="color:rgb(36, 41, 46);">功能名称</font>** | **<font style="color:rgb(36, 41, 46);">字节数</font>** | **<font style="color:rgb(36, 41, 46);">初始值</font>** | **<font style="color:rgb(36, 41, 46);">权限</font>** | **<font style="color:rgb(36, 41, 46);">取值范围</font>** | **<font style="color:rgb(36, 41, 46);">单位</font>** | **<font style="color:rgb(36, 41, 46);">说明</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">5</font> | <font style="color:rgb(36, 41, 46);">0x05</font> | <font style="color:rgb(36, 41, 46);">舵机ID</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 253</font> | <font style="color:rgb(36, 41, 46);">号</font> | <font style="color:rgb(36, 41, 46);">总线上唯一的主ID标识</font> |
| <font style="color:rgb(36, 41, 46);">6</font> | <font style="color:rgb(36, 41, 46);">0x06</font> | <font style="color:rgb(36, 41, 46);">波特率</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 7</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">0-7分别代表波特率：1000000(0)，500000(1)，250000(2)，128000(3)，115200(4)，76800(5)，57600(6)，38400(7)</font> |
| <font style="color:rgb(36, 41, 46);">7</font> | <font style="color:rgb(36, 41, 46);">0x07</font> | <font style="color:rgb(36, 41, 46);">应答返回延时</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0/50 ~ 253</font> | <font style="color:rgb(36, 41, 46);">2us</font> | <font style="color:rgb(36, 41, 46);">STS此地址无功能，最大可设置返回延时 254*2=508us，0表示最少返回延时，设置<50默认仍然为50（100us)</font> |
| <font style="color:rgb(36, 41, 46);">8</font> | <font style="color:rgb(36, 41, 46);">0x08</font> | <font style="color:rgb(36, 41, 46);">应答状态级别</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 1</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">0：除读指令与PING指令外其它指令不返回应答包；1：对所有指令返回应答包</font> |
| <font style="color:rgb(36, 41, 46);">9</font> | <font style="color:rgb(36, 41, 46);">0x09</font> | <font style="color:rgb(36, 41, 46);">最小角度限制</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 4094</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">多圈绝对位置控制时此值为0</font> |
| <font style="color:rgb(36, 41, 46);">11</font> | <font style="color:rgb(36, 41, 46);">0x0B</font> | <font style="color:rgb(36, 41, 46);">最大角度限制</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">4095</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">1 ~ 4095</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">多圈绝对位置控制时此值为0</font> |
| <font style="color:rgb(36, 41, 46);">13</font> | <font style="color:rgb(36, 41, 46);">0x0D</font> | <font style="color:rgb(36, 41, 46);">最高温度上限</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">70</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 100</font> | <font style="color:rgb(36, 41, 46);">°C</font> | |
| <font style="color:rgb(36, 41, 46);">14</font> | <font style="color:rgb(36, 41, 46);">0x0E</font> | <font style="color:rgb(36, 41, 46);">最高输入电压</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">0.1V</font> | |
| <font style="color:rgb(36, 41, 46);">15</font> | <font style="color:rgb(36, 41, 46);">0x0F</font> | <font style="color:rgb(36, 41, 46);">最低输入电压</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">40</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">0.1V</font> | |
| <font style="color:rgb(36, 41, 46);">16</font> | <font style="color:rgb(36, 41, 46);">0x10</font> | <font style="color:rgb(36, 41, 46);">最大扭矩</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">1000</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 1000</font> | <font style="color:rgb(36, 41, 46);">0.1%</font> | <font style="color:rgb(36, 41, 46);">上电赋值给48号地址转矩限制</font> |
| <font style="color:rgb(36, 41, 46);">18</font> | <font style="color:rgb(36, 41, 46);">0x12</font> | <font style="color:rgb(36, 41, 46);">相位</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">特殊功能字节，无特别需求不可修改</font> |
| <font style="color:rgb(36, 41, 46);">19</font> | <font style="color:rgb(36, 41, 46);">0x13</font> | <font style="color:rgb(36, 41, 46);">卸载条件</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">对应位设置1为开启相应保护，对应位设置0为关闭相应保护</font> |
| <font style="color:rgb(36, 41, 46);">20</font> | <font style="color:rgb(36, 41, 46);">0x14</font> | <font style="color:rgb(36, 41, 46);">LED报警条件</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">对应位设置1为开启闪灯报警，对应位设置0为关闭闪灯报警</font> |
| <font style="color:rgb(36, 41, 46);">21</font> | <font style="color:rgb(36, 41, 46);">0x15</font> | <font style="color:rgb(36, 41, 46);">位置环P 比例系数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">控制电机的比例系数(1/4)</font> |
| <font style="color:rgb(36, 41, 46);">22</font> | <font style="color:rgb(36, 41, 46);">0x16</font> | <font style="color:rgb(36, 41, 46);">位置环D 微分系数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">控制电机的微分系数(1/8)</font> |
| <font style="color:rgb(36, 41, 46);">23</font> | <font style="color:rgb(36, 41, 46);">0x17</font> | <font style="color:rgb(36, 41, 46);">位置环I 积分系数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">控制电机的积分系数</font> |
| <font style="color:rgb(36, 41, 46);">24</font> | <font style="color:rgb(36, 41, 46);">0x18</font> | <font style="color:rgb(36, 41, 46);">最小启动力</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">0.1%</font> | <font style="color:rgb(36, 41, 46);">设置舵机的最小输出启动扭矩</font> |
| <font style="color:rgb(36, 41, 46);">25</font> | <font style="color:rgb(36, 41, 46);">0x19</font> | <font style="color:rgb(36, 41, 46);">积分限制值</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">最大积分值=积分限制值*4，0表示关闭积分限制功能，位置模式0与模式4生效</font> |
| <font style="color:rgb(36, 41, 46);">26</font> | <font style="color:rgb(36, 41, 46);">0x1A</font> | <font style="color:rgb(36, 41, 46);">正向不灵敏区</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 16</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">最小单位为一个最小分辨角度</font> |
| <font style="color:rgb(36, 41, 46);">27</font> | <font style="color:rgb(36, 41, 46);">0x1B</font> | <font style="color:rgb(36, 41, 46);">负向不灵敏区</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 16</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">最小单位为一个最小分辨角度</font> |
| <font style="color:rgb(36, 41, 46);">28</font> | <font style="color:rgb(36, 41, 46);">0x1C</font> | <font style="color:rgb(36, 41, 46);">保护电流</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">511</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 2047</font> | <font style="color:rgb(36, 41, 46);">6.5mA</font> | <font style="color:rgb(36, 41, 46);">最大可设置电流为 500 * 6.5mA = 3250mA</font> |
| <font style="color:rgb(36, 41, 46);">30</font> | <font style="color:rgb(36, 41, 46);">0x1E</font> | <font style="color:rgb(36, 41, 46);">角度分辨率</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">1 ~ 128</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">对传感器最小分辨角度的放大系数</font> |
| <font style="color:rgb(36, 41, 46);">31</font> | <font style="color:rgb(36, 41, 46);">0x1F</font> | <font style="color:rgb(36, 41, 46);">位置偏移</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 8191</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">0 ~ 2047表示0 ~ 2047；2048 ~ 4095表示0 ~ -2047；4096 ~ 6143表示2048 ~ 4095；6144~8191表示-2048 ~ -4095（表示偏位置-4095~4095）</font> |
| <font style="color:rgb(36, 41, 46);">33</font> | <font style="color:rgb(36, 41, 46);">0x21</font> | <font style="color:rgb(36, 41, 46);">运行模式</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 2</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">0：位置伺服模式；1：电机恒速模式；2：PWM开环调速度模式；3：步进模式</font> |
| <font style="color:rgb(36, 41, 46);">34</font> | <font style="color:rgb(36, 41, 46);">0x22</font> | <font style="color:rgb(36, 41, 46);">保持扭矩</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">20</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">1%</font> | <font style="color:rgb(36, 41, 46);">进入过载保护后输出扭矩，如设20表示20%的最大扭矩</font> |
| <font style="color:rgb(36, 41, 46);">35</font> | <font style="color:rgb(36, 41, 46);">0x23</font> | <font style="color:rgb(36, 41, 46);">保护时间</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">200</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">10ms</font> | <font style="color:rgb(36, 41, 46);">当前负载输出超过过载扭力并保持的计时时长，如设200表示2秒，最大可设2.5秒</font> |
| <font style="color:rgb(36, 41, 46);">36</font> | <font style="color:rgb(36, 41, 46);">0x24</font> | <font style="color:rgb(36, 41, 46);">过载扭矩</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">80</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">1%</font> | <font style="color:rgb(36, 41, 46);">启动过载保护时间计时的最大扭力阀值，如设80表示80%的最大扭矩</font> |
| <font style="color:rgb(36, 41, 46);">37</font> | <font style="color:rgb(36, 41, 46);">0x25</font> | <font style="color:rgb(36, 41, 46);">速度闭环P比例系数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">电机恒速模式（模式1）下,速度环比例系数</font> |
| <font style="color:rgb(36, 41, 46);">38</font> | <font style="color:rgb(36, 41, 46);">0x26</font> | <font style="color:rgb(36, 41, 46);">过流保护时间</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">200</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">10ms</font> | <font style="color:rgb(36, 41, 46);">最大可设置254 * 10ms = 2540ms</font> |
| <font style="color:rgb(36, 41, 46);">39</font> | <font style="color:rgb(36, 41, 46);">0x27</font> | <font style="color:rgb(36, 41, 46);">速度闭环I积分系数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">电机恒速模式（模式1）下,速度环积分系数</font> |


## <font style="color:rgb(36, 41, 46);">2.3 SRAM控制</font>
| **<font style="color:rgb(36, 41, 46);">地址DEC</font>** | **<font style="color:rgb(36, 41, 46);">地址HEX</font>** | **<font style="color:rgb(36, 41, 46);">功能名称</font>** | **<font style="color:rgb(36, 41, 46);">字节数</font>** | **<font style="color:rgb(36, 41, 46);">初始值</font>** | **<font style="color:rgb(36, 41, 46);">权限</font>** | **<font style="color:rgb(36, 41, 46);">取值范围</font>** | **<font style="color:rgb(36, 41, 46);">单位</font>** | **<font style="color:rgb(36, 41, 46);">说明</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">40</font> | <font style="color:rgb(36, 41, 46);">0x28</font> | <font style="color:rgb(36, 41, 46);">扭矩开关</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 2</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">写0：关闭扭力输出；写1：打开扭力输出；写2：阻尼输出（STS舵机功能），写128：任意当前位置较正为2048</font> |
| <font style="color:rgb(36, 41, 46);">41</font> | <font style="color:rgb(36, 41, 46);">0x29</font> | <font style="color:rgb(36, 41, 46);">加速度</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 254</font> | <font style="color:rgb(36, 41, 46);">8.7度/秒</font><sup><font style="color:rgb(36, 41, 46);">2</font></sup> | <font style="color:rgb(36, 41, 46);">舵机运行加/减速度，0表示最大加速度</font> |
| <font style="color:rgb(36, 41, 46);">42</font> | <font style="color:rgb(36, 41, 46);">0x2A</font> | <font style="color:rgb(36, 41, 46);">目标位置</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">-32767 ~ 32767</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">绝对位置控制方式，最大对应最大有效角度，BIT15为方向位</font> |
| <font style="color:rgb(36, 41, 46);">44</font> | <font style="color:rgb(36, 41, 46);">0x2C</font> | <font style="color:rgb(36, 41, 46);">PWM开环速度</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">1000</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0~1000</font> | <font style="color:rgb(36, 41, 46);">0.1%</font> | <font style="color:rgb(36, 41, 46);">PWM开环调速度模式下生效，BIT10为方向位</font> |
| <font style="color:rgb(36, 41, 46);">46</font> | <font style="color:rgb(36, 41, 46);">0x2E</font> | <font style="color:rgb(36, 41, 46);">运行速度</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">舵机出厂默认最大速度</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">-32767 ~ 32767</font> | <font style="color:rgb(36, 41, 46);">0.732RPM/0.0146RPM</font> | <font style="color:rgb(36, 41, 46);">控制电机最高运行速度，BIT15为方向位；速度0默认表示最高速度，可通过相位设置0表示停止；速度单位可通过相位设置，0.732RPM/0.0146RPM两种单位，速度单位设置为0.0146RPM，其精度也是0.732RPM</font> |
| <font style="color:rgb(36, 41, 46);">48</font> | <font style="color:rgb(36, 41, 46);">0x30</font> | <font style="color:rgb(36, 41, 46);">转矩限制</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">最大扭矩（16），默认1000</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 1000</font> | <font style="color:rgb(36, 41, 46);">0.1%</font> | <font style="color:rgb(36, 41, 46);">用户可程序修改此值来控制堵转扭矩的输出</font> |
| <font style="color:rgb(36, 41, 46);">50~54</font> | <font style="color:rgb(36, 41, 46);">0x32~0x36</font> | <font style="color:rgb(36, 41, 46);">无定义</font> | <font style="color:rgb(36, 41, 46);">1</font> | | | | | |
| <font style="color:rgb(36, 41, 46);">55</font> | <font style="color:rgb(36, 41, 46);">0x37</font> | <font style="color:rgb(36, 41, 46);">锁标志</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">读写</font> | <font style="color:rgb(36, 41, 46);">0 ~ 1</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">写0关闭写入锁，写入EPROM地址的值掉电保存；写1打开写入锁，写入EPROM地址的值掉电不保存</font> |


## <font style="color:rgb(36, 41, 46);">2.4 SRAM反馈</font>
| **<font style="color:rgb(36, 41, 46);">地址DEC</font>** | **<font style="color:rgb(36, 41, 46);">地址HEX</font>** | **<font style="color:rgb(36, 41, 46);">功能名称</font>** | **<font style="color:rgb(36, 41, 46);">字节数</font>** | **<font style="color:rgb(36, 41, 46);">初始值</font>** | **<font style="color:rgb(36, 41, 46);">权限</font>** | **<font style="color:rgb(36, 41, 46);">取值范围</font>** | **<font style="color:rgb(36, 41, 46);">单位</font>** | **<font style="color:rgb(36, 41, 46);">说明</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">56</font> | <font style="color:rgb(36, 41, 46);">0x38</font> | <font style="color:rgb(36, 41, 46);">当前位置</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">反馈舵机当前绝对位置，BIT15为方向位；步进模式3返回当前位置与目标位置的步进差值，BIT15为方向位</font> |
| <font style="color:rgb(36, 41, 46);">58</font> | <font style="color:rgb(36, 41, 46);">0x3A</font> | <font style="color:rgb(36, 41, 46);">当前速度</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">0.732RPM/0.0146RPM</font> | <font style="color:rgb(36, 41, 46);">反馈当前电机转动的速度，速度单位根据相位设置，BIT15为方向位</font> |
| <font style="color:rgb(36, 41, 46);">60</font> | <font style="color:rgb(36, 41, 46);">0x3C</font> | <font style="color:rgb(36, 41, 46);">当前负载</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">0.1%</font> | <font style="color:rgb(36, 41, 46);">当前控制输出驱动电机的电压占空比，BIT10为方向位</font> |
| <font style="color:rgb(36, 41, 46);">62</font> | <font style="color:rgb(36, 41, 46);">0x3E</font> | <font style="color:rgb(36, 41, 46);">当前电压</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">0.1V</font> | <font style="color:rgb(36, 41, 46);">当前舵机工作电压</font> |
| <font style="color:rgb(36, 41, 46);">63</font> | <font style="color:rgb(36, 41, 46);">0x3F</font> | <font style="color:rgb(36, 41, 46);">当前温度</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">°C</font> | <font style="color:rgb(36, 41, 46);">当前舵机内部工作温度</font> |
| <font style="color:rgb(36, 41, 46);">64</font> | <font style="color:rgb(36, 41, 46);">0x40</font> | <font style="color:rgb(36, 41, 46);">异步写标志</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">采用异步写指令时，标志位</font> |
| <font style="color:rgb(36, 41, 46);">65</font> | <font style="color:rgb(36, 41, 46);">0x41</font> | <font style="color:rgb(36, 41, 46);">舵机状态</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">对应位被置1表示相应错误出现</font> |
| <font style="color:rgb(36, 41, 46);">66</font> | <font style="color:rgb(36, 41, 46);">0x42</font> | <font style="color:rgb(36, 41, 46);">移动标志</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">舵机在运动时标志为1，舵机到达目标并且停止时为0；舵机无更新目标位置保持为0</font> |
| <font style="color:rgb(36, 41, 46);">67</font> | <font style="color:rgb(36, 41, 46);">0x43</font> | <font style="color:rgb(36, 41, 46);">目标位置</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">0</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">0.087度</font> | <font style="color:rgb(36, 41, 46);">当前目标位置</font> |
| <font style="color:rgb(36, 41, 46);">69</font> | <font style="color:rgb(36, 41, 46);">0x45</font> | <font style="color:rgb(36, 41, 46);">当前电流</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">6.5mA</font> | <font style="color:rgb(36, 41, 46);">反馈当前电机相电流</font> |
| <font style="color:rgb(36, 41, 46);">71</font> | <font style="color:rgb(36, 41, 46);">0x47</font> | <font style="color:rgb(36, 41, 46);">无定义</font> | <font style="color:rgb(36, 41, 46);">2</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | |


## <font style="color:rgb(36, 41, 46);">3.5 出厂参数</font>
| **<font style="color:rgb(36, 41, 46);">地址DEC</font>** | **<font style="color:rgb(36, 41, 46);">地址HEX</font>** | **<font style="color:rgb(36, 41, 46);">功能名称</font>** | **<font style="color:rgb(36, 41, 46);">字节数</font>** | **<font style="color:rgb(36, 41, 46);">初始值</font>** | **<font style="color:rgb(36, 41, 46);">权限</font>** | **<font style="color:rgb(36, 41, 46);">取值范围</font>** | **<font style="color:rgb(36, 41, 46);">单位</font>** | **<font style="color:rgb(36, 41, 46);">说明</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">80</font> | <font style="color:rgb(36, 41, 46);">0x50</font> | <font style="color:rgb(36, 41, 46);">移动速度阀值</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> |
| <font style="color:rgb(36, 41, 46);">81</font> | <font style="color:rgb(36, 41, 46);">0x51</font> | <font style="color:rgb(36, 41, 46);">DTs(ms)</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> |
| <font style="color:rgb(36, 41, 46);">82</font> | <font style="color:rgb(36, 41, 46);">0x52</font> | <font style="color:rgb(36, 41, 46);">速度单位系数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> |
| <font style="color:rgb(36, 41, 46);">83</font> | <font style="color:rgb(36, 41, 46);">0x53</font> | <font style="color:rgb(36, 41, 46);">Hts(ns)</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">20.83ns，sms舵机固件>=2.54有效，其它版本保持0</font> |
| <font style="color:rgb(36, 41, 46);">84</font> | <font style="color:rgb(36, 41, 46);">0x54</font> | <font style="color:rgb(36, 41, 46);">最大速度限制</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">单位0.732rpm</font> |
| <font style="color:rgb(36, 41, 46);">85</font> | <font style="color:rgb(36, 41, 46);">0x55</font> | <font style="color:rgb(36, 41, 46);">加速度限制</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> |
| <font style="color:rgb(36, 41, 46);">86</font> | <font style="color:rgb(36, 41, 46);">0x56</font> | <font style="color:rgb(36, 41, 46);">加速度倍数</font> | <font style="color:rgb(36, 41, 46);">1</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">只读</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">–</font> | <font style="color:rgb(36, 41, 46);">加速度为0时加速度倍数生效，加速度倍数与加速度同时为0表示舵机响应速度最快</font> |


# <font style="color:rgb(36, 41, 46);">3 特殊字节解释</font>
## <font style="color:rgb(36, 41, 46);">3.1 舵机相位</font>
+ **<font style="color:rgb(36, 41, 46);">位数/位权重：说明</font>**
+ <font style="color:rgb(36, 41, 46);">BIT0（1）：驱动方向相位；(0)正向，(1)反向</font>
+ <font style="color:rgb(36, 41, 46);">BIT1（2）：驱动桥模式；(0)无刷，(1)有刷，重启生效</font>
+ <font style="color:rgb(36, 41, 46);">BIT2（4）：速度单位；(0)0.732RPM，(1)0.0146RPM</font>
+ <font style="color:rgb(36, 41, 46);">BIT3（8）：速度模式；(0)速度0表示停止，(1)速度0表示最高速度</font>
+ <font style="color:rgb(36, 41, 46);">BIT4（16）：角度反馈模式；(0)反馈单圈角度，(1)反馈全角度</font>
+ <font style="color:rgb(36, 41, 46);">BIT5（32）：驱动桥配置，(0)独立H桥，(1)集成H桥</font>
+ <font style="color:rgb(36, 41, 46);">BIT6（64）：PWM频率，(0)24kHz，(1)16kHz</font>
+ <font style="color:rgb(36, 41, 46);">BIT7（128）：位置反馈方向相位，(0)正向，(1)反向</font>
+ <font style="color:rgb(36, 41, 46);background-color:rgb(255, 249, 233);">如果同时设置多个位，舵机的相位值为各个位值之和。例如：原相位值为0，舵机运行反向，则相位值为128+1=129；</font>

## <font style="color:rgb(36, 41, 46);">3.2 舵机状态</font>
**<font style="color:rgb(36, 41, 46);">舵机状态：0表示正常，1表示异常</font>**

+ **<font style="color:rgb(36, 41, 46);">位数/位权重：说明</font>**
+ <font style="color:rgb(36, 41, 46);">BIT0（1）：电压状态</font>
+ <font style="color:rgb(36, 41, 46);">BIT1（2）：磁编码状态</font>
+ <font style="color:rgb(36, 41, 46);">BIT2（4）：温度状态</font>
+ <font style="color:rgb(36, 41, 46);">BIT3（8）：电流状态</font>
+ <font style="color:rgb(36, 41, 46);">BIT4（16）：----</font>
+ <font style="color:rgb(36, 41, 46);">BIT5（32）：负载状态</font>
+ <font style="color:rgb(36, 41, 46);">BIT6（64）：----</font>
+ <font style="color:rgb(36, 41, 46);">BIT7（128）：----</font>
+ <font style="color:rgb(36, 41, 46);background-color:rgb(255, 249, 233);">如果同时有多种状态，舵机的状态值为各个位值之和。例如：电压过压/欠压与舵机过热，则舵机状态值为4+1=5；</font>

## <font style="color:rgb(36, 41, 46);">3.3 卸载条件</font>
**<font style="color:rgb(36, 41, 46);">卸载条件：0表示关闭，1表示开启</font>**

+ **<font style="color:rgb(36, 41, 46);">位数/位权重：说明</font>**
+ <font style="color:rgb(36, 41, 46);">BIT0（1）：电压保护</font>
+ <font style="color:rgb(36, 41, 46);">BIT1（2）：磁编码保护</font>
+ <font style="color:rgb(36, 41, 46);">BIT2（4）：过热保护</font>
+ <font style="color:rgb(36, 41, 46);">BIT3（8）：过流保护</font>
+ <font style="color:rgb(36, 41, 46);">BIT4（16）：----</font>
+ <font style="color:rgb(36, 41, 46);">BIT5（32）：负载过载</font>
+ <font style="color:rgb(36, 41, 46);">BIT6（64）：----</font>
+ <font style="color:rgb(36, 41, 46);">BIT7（128）：----</font>
+ <font style="color:rgb(36, 41, 46);background-color:rgb(255, 249, 233);">如果同时设置多个位，舵机的卸载条件值为各位值之和。例如：电压保护与过热保护同时开启，则卸载条件值为4+1=5；</font>

## <font style="color:rgb(36, 41, 46);">3.4 LED报警条件</font>
**<font style="color:rgb(36, 41, 46);">LED报警条件：0表示关闭，1表示开启</font>**

+ **<font style="color:rgb(36, 41, 46);">位数/位权重：说明</font>**
+ <font style="color:rgb(36, 41, 46);">BIT0（1）：电压报警</font>
+ <font style="color:rgb(36, 41, 46);">BIT1（2）：磁编码报警</font>
+ <font style="color:rgb(36, 41, 46);">BIT2（4）：过热报警</font>
+ <font style="color:rgb(36, 41, 46);">BIT3（8）：过流报警</font>
+ <font style="color:rgb(36, 41, 46);">BIT4（16）：----</font>
+ <font style="color:rgb(36, 41, 46);">BIT5（32）：负载过载报警</font>
+ <font style="color:rgb(36, 41, 46);">BIT6（64）：----</font>
+ <font style="color:rgb(36, 41, 46);">BIT7（128）：----</font>
+ <font style="color:rgb(36, 41, 46);background-color:rgb(255, 249, 233);">如果同时设置多个位，舵机的LED报警条件值为各位值之和。例如：电压报警与过热报警同时开启，则报警条件值为4+1=5；</font>

# <font style="color:rgb(36, 41, 46);">4 规格书</font>
[ST-3215-C018串型规格书-20241024.pdf](https://wit-motion.yuque.com/attachments/yuque/0/2026/pdf/70451079/1788502092800-0224b211-453d-44c1-bc93-2b7b88fb98b4.pdf)

[ST-3215-C044串型规格书-20251122.pdf](https://wit-motion.yuque.com/attachments/yuque/0/2026/pdf/70451079/1788502095391-5d40d039-8da0-418e-a901-ee5e2ef74eff.pdf)

[ST-3215-C046串型规格书-20251122.pdf](https://wit-motion.yuque.com/attachments/yuque/0/2026/pdf/70451079/1788502094315-e6e794b5-3026-4682-8181-28f17b826101.pdf)

[STS3215-C001串型规格书(增加运动曲线图)-20230624.pdf](https://wit-motion.yuque.com/attachments/yuque/0/2026/pdf/70451079/1788502095247-8efc2764-d3fd-47f8-aedf-28c34cf0471f.pdf)

# <font style="color:rgb(36, 41, 46);">5.入手教程</font>
[ST系列开发资料，先看入手教程.zip](https://wit-motion.yuque.com/attachments/yuque/0/2026/zip/70451079/1788502178545-5da4e6d7-e509-4e51-9f80-9b569fc7027f.zip)

# <font style="color:rgb(36, 41, 46);">6.开发资料网站</font>
[FT管理平台](http://doc.feetech.cn/#/prodinfodownload?srcType=FTServo-emanual-ab4947a479784a71a8cb7928)
# <font style="color:rgb(36, 41, 46);">1 通信协议概要</font>
<font style="color:rgb(36, 41, 46);">通讯电平采用兼容高速通信的TTL电平方式与具有较强抗干扰能力的RS485方式，通讯仍是采用异步双工，发送与接收信号是异步处理。  
</font><font style="color:rgb(36, 41, 46);">控制器和舵机之间采用问答方式通信，控制器发出指令帧，舵机返回应答帧。  
</font><font style="color:rgb(36, 41, 46);">一个总线控制网络中允许有多个舵机，所以每个舵机都分配有一个网络内唯一的ID号。控制器发出的控制指令中包含ID信息，只有匹配上ID号的舵机才能完整接收这条指令，并返回应答信息。  
</font><font style="color:rgb(36, 41, 46);">通信方式为串行异步方式，一帧数据分为1位起始位，8位数据位和1位停止位，无奇偶校验位，共10位。  
</font><font style="color:rgb(36, 41, 46);">内存表的部分参数采用两个字节的值域时，两个字节顺序根据舵机型号区分，电位器类型舵机为大端格式（高字节在前低字节在后），磁编码类型舵机为小端格式（低字节在前高字节在后）。每款舵机因功能略有不同，因此实际控制时请参照具体型号的内存表为准。</font>

# <font style="color:rgb(36, 41, 46);">2 指令帧</font>
| **<font style="color:rgb(36, 41, 46);">字头</font>** | **<font style="color:rgb(36, 41, 46);">ID号</font>** | **<font style="color:rgb(36, 41, 46);">数据长度</font>** | **<font style="color:rgb(36, 41, 46);">指令</font>** | **<font style="color:rgb(36, 41, 46);">参数</font>** | **<font style="color:rgb(36, 41, 46);">校验和</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">0xFF 0xFF</font> | <font style="color:rgb(36, 41, 46);">ID</font> | <font style="color:rgb(36, 41, 46);">Length</font> | <font style="color:rgb(36, 41, 46);">Instruction</font> | <font style="color:rgb(36, 41, 46);">Parameter1 …Parameter N</font> | <font style="color:rgb(36, 41, 46);">Check Sum</font> |


+ <font style="color:rgb(36, 41, 46);">字头：连续收到两个0xFF ,表示有数据包到达。  
</font><font style="color:rgb(36, 41, 46);">ID号：每个舵机都有一个ID号。ID号范围0～253,转换为十六进制0x00～0xFD。</font>
+ <font style="color:rgb(36, 41, 46);">广播ID：ID号254为广播ID,若控制器发出的ID号为254(0xFE)，所有的舵机均接收指令，除PING指令外其它指令均不返回应答信息(多个舵机连接在总线上不能使用广播PING指令)。</font>
+ <font style="color:rgb(36, 41, 46);">数据长度：等于待发送的参数N加上2，即“N+2”。</font>
+ <font style="color:rgb(36, 41, 46);">指令：数据包操作功能码，详见1.3指令类型。</font>
+ <font style="color:rgb(36, 41, 46);">参数：除指令另外需要补充的控制信息，参数最大支持双字节参数表示一个内存值，字节顺序参考舵机使用手册内存控制表(不同型号舵机字节顺序不一样)。</font>
+ <font style="color:rgb(36, 41, 46);">校验和：校验和Check Sum，计算方法如下  
</font><font style="color:rgb(36, 41, 46);">Check Sum = ~ (ID + Length + Instruction + Parameter1 + … Parameter N) 若括号内的计算和超出255, 则取最低的一个字节，“~”表示取反。</font>

# <font style="color:rgb(36, 41, 46);">3 应答帧</font>
| **<font style="color:rgb(36, 41, 46);">字头</font>** | **<font style="color:rgb(36, 41, 46);">ID号</font>** | **<font style="color:rgb(36, 41, 46);">数据长度</font>** | **<font style="color:rgb(36, 41, 46);">状态码</font>** | **<font style="color:rgb(36, 41, 46);">参数</font>** | **<font style="color:rgb(36, 41, 46);">校验和</font>** |
| :--- | :--- | :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">0xFF 0xFF</font> | <font style="color:rgb(36, 41, 46);">ID</font> | <font style="color:rgb(36, 41, 46);">Length</font> | <font style="color:rgb(36, 41, 46);">ERROR</font> | <font style="color:rgb(36, 41, 46);">Parameter1 …Parameter N</font> | <font style="color:rgb(36, 41, 46);">Check Sum</font> |


<font style="color:rgb(36, 41, 46);">返回的应答帧包含舵机的当前状态ERROR，若舵机当前工作状态不正常，会通过这个字节反映出来（各状态所代表意义详见手册内存控制表），若ERROR为0，则舵机无报错信息。</font>

# <font style="color:rgb(36, 41, 46);">4 指令类型</font>
| **<font style="color:rgb(36, 41, 46);">指令</font>** | **<font style="color:rgb(36, 41, 46);">功能</font>** | **<font style="color:rgb(36, 41, 46);">值</font>** | **<font style="color:rgb(36, 41, 46);">参数长度</font>** |
| :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">PING（查询）</font> | <font style="color:rgb(36, 41, 46);">查询工作状态</font> | <font style="color:rgb(36, 41, 46);">0x01</font> | <font style="color:rgb(36, 41, 46);">0</font> |
| <font style="color:rgb(36, 41, 46);">READ DATA（读）</font> | <font style="color:rgb(36, 41, 46);">查询控制表里的数据</font> | <font style="color:rgb(36, 41, 46);">0x02</font> | <font style="color:rgb(36, 41, 46);">2</font> |
| <font style="color:rgb(36, 41, 46);">WRITE DATA（写）</font> | <font style="color:rgb(36, 41, 46);">往控制表里写入数据</font> | <font style="color:rgb(36, 41, 46);">0x03</font> | <font style="color:rgb(36, 41, 46);">不小于2</font> |
| <font style="color:rgb(36, 41, 46);">REGWRITE DATA（异步写）</font> | <font style="color:rgb(36, 41, 46);">类似于WRITE DATA，但是控制字符写入后并不马上动作，直到ACTION指令到达</font> | <font style="color:rgb(36, 41, 46);">0x04</font> | <font style="color:rgb(36, 41, 46);">不小于4</font> |
| <font style="color:rgb(36, 41, 46);">ACTION（执行异步写）</font> | <font style="color:rgb(36, 41, 46);">触发REG WRITE写入的动作</font> | <font style="color:rgb(36, 41, 46);">0x05</font> | <font style="color:rgb(36, 41, 46);">0</font> |
| <font style="color:rgb(36, 41, 46);">SYCNREAD DATA（同步读）</font> | <font style="color:rgb(36, 41, 46);">用于同时查询多个舵机</font> | <font style="color:rgb(36, 41, 46);">0x82</font> | <font style="color:rgb(36, 41, 46);">不小于3</font> |
| <font style="color:rgb(36, 41, 46);">SYCNWRITE DATA（同步写））</font> | <font style="color:rgb(36, 41, 46);">用于同时控制多个舵机</font> | <font style="color:rgb(36, 41, 46);">0x83</font> | <font style="color:rgb(36, 41, 46);">不小于2</font> |
| <font style="color:rgb(36, 41, 46);">RESET（状态重置）</font> | <font style="color:rgb(36, 41, 46);">重置舵机状态(重置舵机圈数)</font> | <font style="color:rgb(36, 41, 46);">0x0A</font> | <font style="color:rgb(36, 41, 46);">0</font> |
| <font style="color:rgb(36, 41, 46);">位置校准</font> | <font style="color:rgb(36, 41, 46);">当前位置重校准为指令值</font> | <font style="color:rgb(36, 41, 46);">0x0B</font> | <font style="color:rgb(36, 41, 46);">0</font> |
| <font style="color:rgb(36, 41, 46);">参数恢复指令</font> | <font style="color:rgb(36, 41, 46);">恢复舵机除ID号外的其它参数</font> | <font style="color:rgb(36, 41, 46);">0x06</font> | <font style="color:rgb(36, 41, 46);">0</font> |
| <font style="color:rgb(36, 41, 46);">参数备份指令</font> | <font style="color:rgb(36, 41, 46);">备份当前参数，用于恢复指令</font> | <font style="color:rgb(36, 41, 46);">0x09</font> | <font style="color:rgb(36, 41, 46);">0</font> |
| <font style="color:rgb(36, 41, 46);">重启指令</font> | <font style="color:rgb(36, 41, 46);">用于重启舵机</font> | <font style="color:rgb(36, 41, 46);">0x08</font> | <font style="color:rgb(36, 41, 46);">0</font> |


## <font style="color:rgb(36, 41, 46);">4.1 查询状态指令PING</font>
+ <font style="color:rgb(36, 41, 46);">功能：读取舵机的工作状态</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x01</font>
+ <font style="color:rgb(36, 41, 46);">参数：无</font>
+ <font style="color:rgb(36, 41, 46);">PING指令使用广播地址，舵机同样返回应答信息。</font>

**<font style="color:rgb(36, 41, 46);">例1：读取ID号为1的舵机的工作状态。</font>**<font style="color:rgb(36, 41, 46);">  
</font><font style="color:rgb(36, 41, 46);">指令帧：FF FF 01 02 01 FB（按十六进制发送）</font>

```plain
字头：FF FF
ID：01
长度：02
指令：01
校验和：FB
```

<font style="color:rgb(36, 41, 46);">应答帧： FF FF 01 02 00 FC（十六进制显示）</font>

```plain
字头：FF FF
ID：01
长度：02
状态：00
校验和：FC
```

## <font style="color:rgb(36, 41, 46);">4.2 读指令READ DATA</font>
+ <font style="color:rgb(36, 41, 46);">功能：从舵机内存控制表里读出数据</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x04</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x02</font>
+ <font style="color:rgb(36, 41, 46);">参数1：数据读出段的首地址</font>
+ <font style="color:rgb(36, 41, 46);">参数2：读取数据的长度</font>

**<font style="color:rgb(36, 41, 46);">例2：读取ID为1的舵机的当前位置（低位字节在前，高位字节在后）。位置参数内存表地址为0X38，连续二个字节。</font>**

<font style="color:rgb(36, 41, 46);">指令帧：FF FF 01 04 02 38 02 BE（按十六进制发送）</font>

```plain
字头：FF FF
ID：01
长度：04
指令：02
参数：38 02（当前位置地址 读数据长度）
校验和：BE
```

<font style="color:rgb(36, 41, 46);">应答帧：FF FF 01 04 00 18 05 DD（十六进制显示）</font>

```plain
字头：FF FF
ID：01
长度：04
状态：00
参数：18 05
校验和：DD
```

<font style="color:rgb(36, 41, 46);">读出两个字节数据分别是（小端结构）：低位字节L 0x18 高位字节H 0x05，两字节合成16位数据0X0518，用十进制表示当前的位置为1304。</font>

## <font style="color:rgb(36, 41, 46);">4.3 写指令WRITE DATA</font>
+ <font style="color:rgb(36, 41, 46);">功能：写数据到舵机内存控制表</font>
+ <font style="color:rgb(36, 41, 46);">长度：N+2（N为参数长度）</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x03</font>
+ <font style="color:rgb(36, 41, 46);">参数1：数据写入段的首地址</font>
+ <font style="color:rgb(36, 41, 46);">参数2：写入第1个数据</font>
+ <font style="color:rgb(36, 41, 46);">参数3：写入第2个数据  
</font><font style="color:rgb(36, 41, 46);">…</font>
+ <font style="color:rgb(36, 41, 46);">参数N：写入第n个数据，N=n+1</font>

**<font style="color:rgb(36, 41, 46);">例3：使用广播ID (0xFE)把任意编号舵机的ID设置为1，在内存表里保存ID号的地址为5。</font>**<font style="color:rgb(36, 41, 46);">  
</font><font style="color:rgb(36, 41, 46);">指令帧：FF FF FE 04 03 05 01 F4 (按十六进制发送)</font>

```plain
字头：FF FF
ID：01
长度：04
指令：03
参数：05 01（ID地址 新ID值）
校验和：F4
```

<font style="color:rgb(36, 41, 46);">因为采用广播ID发送指令，所以不会有数据返回。另外内存表EPROM 具有保护锁开关，修改ID前需要把它关掉（置0），不然示例ID号掉电将不保存。详细操作请查阅具体舵机型号的内存表或操作手册。</font>

**<font style="color:rgb(36, 41, 46);">例4：控制ID1舵机以1000步每秒的速度转动到2048的位置。内存表目标位置的首地址为0x2A，所以在地址0x2A处开始写入连续六个字节数据。</font>**

+ <font style="color:rgb(36, 41, 46);">位置数据0x0800(2048)</font>
+ <font style="color:rgb(36, 41, 46);">预留数据0x0000(0)</font>
+ <font style="color:rgb(36, 41, 46);">速度数据0x03E8(1000)</font>

<font style="color:rgb(36, 41, 46);">指令帧：FF FF 01 09 03 2A 00 08 00 00 E8 03 D5（按十六进制发送）</font>

```plain
字头：FF FF
ID：01
长度：09
指令：03
参数：
2A（首地址）
00 08（位置）
00 00（预留）
E8 03（速度）
校验和：D5
```

<font style="color:rgb(36, 41, 46);">应答帧：FF FF 01 02 00 FC（十六进制显示）</font>

```plain
字头：FF FF
ID：01
长度：02
状态：00
校验和：FC
```

<font style="color:rgb(36, 41, 46);">返回工作状态为0，表示舵机正确无错接收到指令并已开始执行。发送指令包的ID使用非广播ID (0xFE)，所以指令接收完成后舵机将返回状态包。</font>

## <font style="color:rgb(36, 41, 46);">4.4 异步写指令REG WRITE</font>
<font style="color:rgb(36, 41, 46);">REG WRITE指令相似于WRITE DATA，只是执行的时间不同。当收到REG WRITE指令帧时，把收到的数据储存在缓冲区备用，并把异步写标志寄存器置1。当收到ACTION指令后，储存的指令最终被执行。</font>

+ <font style="color:rgb(36, 41, 46);">长度：N+2（N为参数长度）</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x04</font>
+ <font style="color:rgb(36, 41, 46);">参数1：数据要写入区的首地址</font>
+ <font style="color:rgb(36, 41, 46);">参数2：写入的第1个数据</font>
+ <font style="color:rgb(36, 41, 46);">参数3：写入的第2个数据</font>
+ <font style="color:rgb(36, 41, 46);">参数N：写入的第n个数据，N=n+1</font>

**<font style="color:rgb(36, 41, 46);">例5：控制ID1到ID10舵机以1000每秒的速度转动到2048的位置。</font>**

```plain
ID 1：异步写指令帧：FF FF 01 09 04 2A 00 08 00 00 E8 03 D4 
ID 1：应答帧：FF FF 01 02 00 FC
ID 2：异步写指令帧：FF FF 02 09 04 2A 00 08 00 00 E8 03 D3 
ID 2：应答帧：FF FF 02 02 00 FB
ID 3：异步写指令帧：FF FF 03 09 04 2A 00 08 00 00 E8 03 D2 
ID 3：应答帧：FF FF 03 02 00 FA
ID 4：异步写指令帧：FF FF 04 09 04 2A 00 08 00 00 E8 03 D1 
ID 4：应答帧：FF FF 04 02 00 F9
ID 5：异步写指令帧：FF FF 05 09 04 2A 00 08 00 00 E8 03 D0 
ID 5：应答帧：FF FF 05 02 00 F8
ID 6：异步写指令帧：FF FF 06 09 04 2A 00 08 00 00 E8 03 CF 
ID 6：应答帧：FF FF 06 02 00 F7
ID 7：异步写指令帧：FF FF 07 09 04 2A 00 08 00 00 E8 03 CE 
ID 7：应答帧：FF FF 07 02 00 F6
ID 8：异步写指令帧：FF FF 08 09 04 2A 00 08 00 00 E8 03 CD 
ID 8：应答帧：FF FF 08 02 00 F5
ID 9：异步写指令帧：FF FF 09 09 04 2A 00 08 00 00 E8 03 CC 
ID 9：应答帧：FF FF 09 02 00 F4
ID10：异步写指令帧：FF FF 0A 09 04 2A 00 08 00 00 E8 03 CB
ID10：应答帧：FF FF 0A 02 00 F3
```

## <font style="color:rgb(36, 41, 46);">4.5 执行异步写指令ACTION</font>
+ <font style="color:rgb(36, 41, 46);">功能：触发REG WRITE指令</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x05</font>
+ <font style="color:rgb(36, 41, 46);">参数：无</font>

<font style="color:rgb(36, 41, 46);">1、ACTION 指令在同时控制多个舵机时非常有用。  
</font><font style="color:rgb(36, 41, 46);">2、在控制多个舵机时，使用ACTION指令可以使第一个和最后一个舵机同时执行各自的动作，中间无延时。  
</font><font style="color:rgb(36, 41, 46);">3、对多个舵机发送ACTION指令时，要用到广播ID（0xFE）因此，发送此指令不会有数据帧返回。</font>

**<font style="color:rgb(36, 41, 46);">例6：控制ID1到ID10舵机以1000每秒的速度转动到2048的位置的异步写指令发完后，需要执行异步写指令。</font>**

```plain
指令帧：FF FF FE 02 05 FA
应答帧：无
```

## <font style="color:rgb(36, 41, 46);">4.6 同步写指令SYNC WRITE</font>
+ <font style="color:rgb(36, 41, 46);">功能：用于同时控制多个舵机。</font>
+ <font style="color:rgb(36, 41, 46);">ID：0xFE</font>
+ <font style="color:rgb(36, 41, 46);">长度：(L+1)*n+4（L：发给每个舵机的数据长度，n：舵机的个数）</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x83</font>
+ <font style="color:rgb(36, 41, 46);">参数1：写入数据的首地址</font>
+ <font style="color:rgb(36, 41, 46);">参数2：写入的数据的长度(L)</font>
+ <font style="color:rgb(36, 41, 46);">参数3：第1个舵机的ID号</font>
+ <font style="color:rgb(36, 41, 46);">参数4：写入第1个舵机的第1个数据</font>
+ <font style="color:rgb(36, 41, 46);">参数5：写入第1个舵机的第2个数据  
</font><font style="color:rgb(36, 41, 46);">…</font>
+ <font style="color:rgb(36, 41, 46);">参数L+3：写入第1个舵机的第L个数据</font>
+ <font style="color:rgb(36, 41, 46);">参数L+4：第2个舵机的ID号</font>
+ <font style="color:rgb(36, 41, 46);">参数L+5：写入第2个舵机的第1个数据</font>
+ <font style="color:rgb(36, 41, 46);">参数L+6：写入第2个舵机的第2个数据  
</font><font style="color:rgb(36, 41, 46);">…</font>
+ <font style="color:rgb(36, 41, 46);">参数2L+4：写入第2个舵机的第L个数据  
</font><font style="color:rgb(36, 41, 46);">…</font>

<font style="color:rgb(36, 41, 46);">不同于REG WRITE+ACTION指令的是实时性比它更高，一条SYNC WRITE指令可一次修改多个舵机的控制表内容，而REG WRITE+ACTION指令是分步做到的。 尽管如此，使用SYNC WRITE指令时，写入的数据长度和保存数据的首地址必须相同。</font>

**<font style="color:rgb(36, 41, 46);">例7：对ID1-ID4共4个舵机首地址0x2A写入位置0x0800时间0X0000和速度0x03E8 (低位字节在前，高位节位在后)。</font>**<font style="color:rgb(36, 41, 46);">  
</font><font style="color:rgb(36, 41, 46);">指令帧: FF FF FE 20 83 2A 06 01 00 08 00 00 E8 03 02 00 08 00 00 E8 03 03 00 08 00 00 E8 03 04 00 08 00 00 E8 03 58（按十六进制发送）</font>

```plain
字头：FF FF
ID：FE
有效数据长度：20
指令：83
参数：
2A 06（首地址 数据长度）
01 00 08 00 00 E8 03（ID1舵机指令）
02 00 08 00 00 E8 03（ID2舵机指令）
03 00 08 00 00 E8 03（ID3舵机指令）
04 00 08 00 00 E8 03（ID4舵机指令）
校验和：58
```

## <font style="color:rgb(36, 41, 46);">4.7 同步读指令SYNC READ</font>
+ <font style="color:rgb(36, 41, 46);">功能：用于同时查询多个舵机。</font>
+ <font style="color:rgb(36, 41, 46);">ID：0xFE</font>
+ <font style="color:rgb(36, 41, 46);">长度：n+4（n为舵机个数）</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x82</font>
+ <font style="color:rgb(36, 41, 46);">参数1：读数据的首地址</font>
+ <font style="color:rgb(36, 41, 46);">参数2：读数据的长度</font>
+ <font style="color:rgb(36, 41, 46);">参数3：第1个舵机的ID号</font>
+ <font style="color:rgb(36, 41, 46);">参数4：第2个舵机的ID号  
</font><font style="color:rgb(36, 41, 46);">…</font>
+ <font style="color:rgb(36, 41, 46);">参数N：第n个舵机的ID号，N=n+2</font>

<font style="color:rgb(36, 41, 46);">一条SYNC READ指令可一次查询多个舵机的控制表内容，同步读指令中指定了需要查询舵机的ID，舵机返回应答包顺序按指令包中ID顺序返回，使用SYNC READ指令时，所有查询的数据长度和数据的首地址必须相同（此指令针对部分串行总线舵机开放）。</font>

**<font style="color:rgb(36, 41, 46);">例8：查询ID1-ID2共2个舵机的当前位置、当前速度、当前负载、当前电压、当前温度（首地址0x38，共8字数据，低位字节在前，高位节位在后）。</font>**

<font style="color:rgb(36, 41, 46);">指令帧：FF FF FE 06 82 38 08 01 02 36</font>

```plain
字头：FF FF
ID：FE
长度：06
指令：82
参数：
38 08（数据首地址 数据长度）
01 02（ID01 ID02）
校验和：36
```

<font style="color:rgb(36, 41, 46);">应答帧：</font>

```plain
ID01舵机：FF FF 01 0A 00 00 08 00 00 00 00 79 1E 55 
ID02舵机：FF FF 02 0A 00 FF 07 00 00 00 00 77 23 53
```

<font style="color:rgb(36, 41, 46);">应答帧可按读指令进行解码</font>

## <font style="color:rgb(36, 41, 46);">4.8 状态重置指令RESET</font>
+ <font style="color:rgb(36, 41, 46);">功能：重置舵机状态（重置舵机圈数）</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x0A</font>
+ <font style="color:rgb(36, 41, 46);">参数：无</font>

**<font style="color:rgb(36, 41, 46);">例9：复位舵机，ID号为01。</font>**

```plain
指令帧：FF FF 01 02 0A F2（按十六进制发送）
应答帧：FF FF 01 02 00 FC（十六进制显示）
```

## <font style="color:rgb(36, 41, 46);">4.9 位置校准指令</font>
+ <font style="color:rgb(36, 41, 46);">功能：当前位置重校准为设定值</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02或0x04</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x0B</font>
+ <font style="color:rgb(36, 41, 46);">参数：无或设定值</font>

**<font style="color:rgb(36, 41, 46);">备注：位置校准指令无参数表示当前位置校准为中位；校准指令只支持部分型号舵机，舵机型号支持情况查阅下表说明。</font>**

**<font style="color:rgb(36, 41, 46);">例10：当前位置重校准为中位。</font>**

```plain
指令帧：FF FF 01 02 0B F1（按十六进制发送）
应答帧：FF FF 01 02 00 FC（十六进制显示）
```

**<font style="color:rgb(36, 41, 46);">例11：当前位置重校准为1024。</font>**<font style="color:rgb(36, 41, 46);">  
</font><font style="color:rgb(36, 41, 46);">指令帧：FF FF 01 04 0B 00 04 EB（按十六进制发送）</font>

```plain
字头：FF FF
ID：01
长度：04
指令：0B
设定值：00 04（1024）
校验和：EB
```

<font style="color:rgb(36, 41, 46);">应答帧：FF FF 01 02 00 FC（十六进制显示）</font>

```plain
字头：FF FF
ID：01
长度：02
状态：00
校验和：FC
```

| **<font style="color:rgb(36, 41, 46);">舵机型号</font>** | **<font style="color:rgb(36, 41, 46);">固件版本</font>** | **<font style="color:rgb(36, 41, 46);">生效条件</font>** | **<font style="color:rgb(36, 41, 46);">备注</font>** |
| :--- | :--- | :--- | :--- |
| <font style="color:rgb(36, 41, 46);">SMS舵机</font> | <font style="color:rgb(36, 41, 46);"><=2.54</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">支持扭矩开关写128实现中位校准</font> |
| <font style="color:rgb(36, 41, 46);">STS舵机</font> | <font style="color:rgb(36, 41, 46);">>=3.10</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">支持无参数与有参数指令，支持扭矩开关写128实现中位校准</font> |
| <font style="color:rgb(36, 41, 46);">HLS舵机</font> | <font style="color:rgb(36, 41, 46);">>=3.43</font> | <font style="color:rgb(36, 41, 46);">无</font> | <font style="color:rgb(36, 41, 46);">支持无参数与有参数指令，不支持扭矩开关写128实现中位校准</font> |


## <font style="color:rgb(36, 41, 46);">4.10 参数恢复指令</font>
+ <font style="color:rgb(36, 41, 46);">功能：恢复舵机除ID号外其它参数</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x06</font>
+ <font style="color:rgb(36, 41, 46);">参数：无</font>

**<font style="color:rgb(36, 41, 46);">例11：恢复舵机参数。</font>**

```plain
指令帧：FF FF 01 02 06 F6（按十六进制发送）
应答帧：FF FF 01 02 00 FC（十六进制显示）
```

**<font style="color:rgb(36, 41, 46);">备注：恢复舵机参数前先解锁eprom参数</font>**

## <font style="color:rgb(36, 41, 46);">4.11 参数备份指令</font>
+ <font style="color:rgb(36, 41, 46);">功能：参数备份（用于参数恢复指令）</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x09</font>
+ <font style="color:rgb(36, 41, 46);">参数：无</font>

**<font style="color:rgb(36, 41, 46);">例12：备份舵机参数。</font>**

```plain
指令帧：FF FF 01 02 09 F3（按十六进制发送）
应答帧：FF FF 01 02 00 FC（十六进制显示）
```

**<font style="color:rgb(36, 41, 46);">备注：备份舵机参数前先解锁eprom参数</font>**

## <font style="color:rgb(36, 41, 46);">4.12 重启指令</font>
+ <font style="color:rgb(36, 41, 46);">功能：重启指令（重启舵机）</font>
+ <font style="color:rgb(36, 41, 46);">长度：0x02</font>
+ <font style="color:rgb(36, 41, 46);">指令：0x08</font>
+ <font style="color:rgb(36, 41, 46);">参数：无</font>

**<font style="color:rgb(36, 41, 46);">例13：重启舵机。</font>**

```plain
指令帧：FF FF 01 02 08 F4（按十六进制发送）
应答帧：无（重启时间约800ms）
```

**<font style="color:rgb(36, 41, 46);">备注：重启舵机前，先关闭扭矩开关</font>**
