# 2. ROS 2 通信机制

在 ROS 2 中，节点之间的通信主要基于四种方式：**Topic (话题)**、**Service (服务)**、**Action (动作)** 和 **Parameters (参数)**。但在底层实现上，ROS 2 去除了 Master 节点，转而使用基于 DDS 的中间件进行去中心化的自动发现和通信。

## 2.1 话题通信 (Topic Communication)

### 话题通信简介

话题通信是节点之间通过**发布/订阅**模型交换数据的方式。它适用于连续的数据流（如传感器数据、机器人状态）。

*   **DDS 自动发现**：在 ROS 2 中，发布者和订阅者只要在同一个网络（Domain ID 相同），就能自动发现对方，无需 Master 介入。
*   **通信模型**：
    *   **Publisher (发布者)**: 发送消息。
    *   **Subscriber (订阅者)**: 接收消息。

<p align="center">
  <a>
  <img src="https://docs.ros.org/en/humble/_images/Topic-SinglePublisherandSingleSubscriber.gif" alt="ros2_topic" width="600">
  </a>
</p>

---

### 动手实践：话题通信 (C++)

**目标**：创建 C++ 发布者（发送 "Hello World" + 计数）和订阅者。

#### 1. 创建功能包
```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_cmake cpp_topic_pkg --dependencies rclcpp std_msgs
```

#### 2. 编写发布者 (Publisher)
新建 `src/cpp_topic_pkg/src/publisher.cpp`：

```cpp
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

// 继承自 rclcpp::Node
class TopicPublisher : public rclcpp::Node
{
public:
  TopicPublisher() : Node("cpp_publisher")
  {
    // 创建发布者：话题名 "topic", 队列长度 10
    publisher_ = this->create_publisher<std_msgs::msg::String>("topic", 10);
    
    // 创建定时器：每 500ms 触发一次回调
    timer_ = this->create_wall_timer(
      500ms, std::bind(&TopicPublisher::timer_callback, this));
  }

private:
  void timer_callback()
  {
    auto message = std_msgs::msg::String();
    message.data = "Hello World: " + std::to_string(count_++);
    RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", message.data.c_str());
    publisher_->publish(message);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  size_t count_ = 0;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TopicPublisher>());
  rclcpp::shutdown();
  return 0;
}
```

<p align="center">
  <a>
    <img src="./images/topic_publisher_c.png" width="600" height="auto" alt="rqt_graph">
  </a>
</p>


#### 3. 编写订阅者 (Subscriber)
新建 `src/cpp_topic_pkg/src/subscriber.cpp`：

```cpp
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using std::placeholders::_1;

class TopicSubscriber : public rclcpp::Node
{
public:
  TopicSubscriber() : Node("cpp_subscriber")
  {
    // 创建订阅者
    subscription_ = this->create_subscription<std_msgs::msg::String>(
      "topic", 10, std::bind(&TopicSubscriber::topic_callback, this, _1));
  }

private:
  void topic_callback(const std_msgs::msg::String & msg) const
  {
    RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg.data.c_str());
  }
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TopicSubscriber>());
  rclcpp::shutdown();
  return 0;
}
```

<p align="center">
  <a>
    <img src="./images/topic_subscriber_c.png" width="600" height="auto" alt="rqt_graph">
  </a>
</p>

#### 4. 配置 CMakeLists.txt
在 `add_executable` 之前添加依赖，在文件末尾添加安装规则：

```cmake
add_executable(talker src/publisher.cpp)
ament_target_dependencies(talker rclcpp std_msgs)

add_executable(listener src/subscriber.cpp)
ament_target_dependencies(listener rclcpp std_msgs)

install(TARGETS
  talker
  listener
  DESTINATION lib/${PROJECT_NAME}
)
```

<p align="center">
  <a>
    <img src="./images/topic_cmakelists.png" width="600" height="auto" alt="rqt_graph">
  </a>
</p>


#### 5. 编译与运行测试

代码编写和配置完成后，我们需要编译工作空间并运行节点来验证通信是否正常。

**1. 编译工作空间**
回到工作空间根目录。为了加快速度，我们使用 `--packages-select` 参数只编译当前的包：

```bash
cd ~/ros2_ws
colcon build --packages-select cpp_topic_pkg
```

**2. 运行发布者 (Talker)**
打开第一个终端，加载环境并启动发布者节点：
```bash
# 务必先加载环境
source install/setup.bash
# 语法：ros2 run <包名> <可执行文件名>
ros2 run cpp_topic_pkg talker
```
*预期输出：* 终端将每隔 0.5 秒打印一次日志：
`[INFO] [cpp_publisher]: Publishing: 'Hello World: 0'`
`[INFO] [cpp_publisher]: Publishing: 'Hello World: 1'`...

**3. 运行订阅者 (Listener)**
打开**第二个**终端，同样加载环境（每个新终端都需要加载），然后启动订阅者：
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run cpp_topic_pkg listener
```
*预期输出：* 你会看到订阅者接收到了发布者发出的消息：
`[INFO] [cpp_subscriber]: I heard: 'Hello World: 0'`
`[INFO] [cpp_subscriber]: I heard: 'Hello World: 1'`...

<p align="center">
  <a>
    <img src="./images/topic_cpp_result.png" width="600" height="auto" alt="cpp_topic_result">
  </a>
</p>

**4. 停止运行**
在任意终端中按下 `Ctrl + C` 即可停止节点运行。

---

### 动手实践：话题通信 (Python)

**目标**：使用 Python 实现相同功能。

#### 1. 创建功能包
```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python py_topic_pkg --dependencies rclpy std_msgs
```

#### 2. 编写发布者
新建 `src/py_topic_pkg/py_topic_pkg/publisher.py`：

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MinimalPublisher(Node):
    def __init__(self):
        super().__init__('py_publisher')
        self.publisher_ = self.create_publisher(String, 'topic', 10)
        timer_period = 0.5  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        msg = String()
        msg.data = 'Hello World: %d' % self.i
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg.data)
        self.i += 1

def main(args=None):
    rclpy.init(args=args)
    minimal_publisher = MinimalPublisher()
    rclpy.spin(minimal_publisher)
    minimal_publisher.destroy_node()
    rclpy.shutdown()
```

<p align="center">
  <a>
    <img src="./images/topic_pub_py.png" width="600" height="auto" alt="">
  </a>
</p>

#### 3. 编写订阅者
新建 `src/py_topic_pkg/py_topic_pkg/subscriber.py`：

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class MinimalSubscriber(Node):
    def __init__(self):
        super().__init__('py_subscriber')
        self.subscription = self.create_subscription(
            String, 'topic', self.listener_callback, 10)

    def listener_callback(self, msg):
        self.get_logger().info('I heard: "%s"' % msg.data)

def main(args=None):
    rclpy.init(args=args)
    minimal_subscriber = MinimalSubscriber()
    rclpy.spin(minimal_subscriber)
    minimal_subscriber.destroy_node()
    rclpy.shutdown()
```


<p align="center">
  <a>
    <img src="./images/topic_sub_py.png" width="600" height="auto" alt="">
  </a>
</p>


#### 4. 配置 setup.py
在 `entry_points` 中注册节点：

```python
    entry_points={
        'console_scripts': [
            'talker = py_topic_pkg.publisher:main',
            'listener = py_topic_pkg.subscriber:main',
        ],
    },
```

<p align="center">
  <a>
    <img src="./images/topic_setup.png" width="600" height="auto" alt="">
  </a>
</p>

---

### 编译与运行
```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

*   **终端 1 (C++ 发布):** `ros2 run cpp_topic_pkg talker`
*   **终端 2 (Python 订阅):** `ros2 run py_topic_pkg listener`

<p align="center">
  <a>
    <img src="./images/topic_py_result.png" width="600" height="auto" alt="cpp_py_result">
  </a>
</p>


### ROS 2 话题常用命令

*   `ros2 topic list`: 列出所有话题。
*   `ros2 topic info /topic`: 查看话题类型和发布/订阅者数量。
*   `ros2 topic echo /topic`: 打印消息内容。
*   `ros2 topic hz /topic`: 查看频率。
*   `ros2 topic pub /topic std_msgs/String "data: 'Hello'"`: 手动发布消息。

----

## 2.2 服务通信 (Service Communication)

### 1. 服务通信原理

服务通信是基于 **C/S (Client-Server)** 模型的一种通信机制。与话题（Topic）的“广播-收听”模式不同，服务通信是**双向的**。

*   **Server (服务端)**: 提供具体的服务能力（比如：计算加法、开关相机、保存地图）。它被动等待请求。
*   **Client (客户端)**: 发起请求（Request），并等待服务端处理完毕后返回响应（Response）。

<p align="center">
  <a href="https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Services/Understanding-ROS2-Services.html">
    <img src="https://docs.ros.org/en/humble/_images/Service-SingleServiceClient.gif" alt="ros2_service_gif" width="500">
  </a>
</p>

> **通俗理解：** 话题像“收音机”，电台只管播，你不听它也播。服务像“点外卖”，你（Client）下单（Request），餐厅（Server）做饭，做好后给你送来（Response）。

---

### 2. 前置准备：创建自定义接口包

在 ROS 2 中，最佳实践是将自定义的消息 (`.msg`) 和服务 (`.srv`) 定义在一个独立的包中。

1.  **创建接口包**：
    ```bash
    cd ~/ros2_ws/src
    ros2 pkg create --build-type ament_cmake tutorial_interfaces
    mkdir -p tutorial_interfaces/srv
    ```

2.  **定义服务文件**：
    创建 `tutorial_interfaces/srv/AddTwoInts.srv`，内容如下：
    ```text
    int64 a
    int64 b
    ---
    int64 sum
    ```
    *(说明：`---` 上方是请求数据，下方是响应数据)*

3.  **修改 `CMakeLists.txt`**：
    ```cmake
    find_package(rosidl_default_generators REQUIRED)
    rosidl_generate_interfaces(${PROJECT_NAME}
      "srv/AddTwoInts.srv"
    )
    ```

4.  **修改 `package.xml`**：
    ```xml
    <build_depend>rosidl_default_generators</build_depend>
    <exec_depend>rosidl_default_runtime</exec_depend>
    <member_of_group>rosidl_interface_packages</member_of_group>
    ```

5.  **编译接口包**（**这一步非常重要，否则后续代码找不到头文件**）：
    ```bash
    cd ~/ros2_ws
    colcon build --packages-select tutorial_interfaces
    source install/setup.bash
    ```

---

### 3. C++ 实现服务通信

**目标**：创建一个服务端计算两个数的和，创建一个客户端发送请求。

#### 第一步：创建功能包
```bash
cd ~/ros2_ws/src
# 注意依赖项中包含了刚才创建的 tutorial_interfaces
ros2 pkg create --build-type ament_cmake cpp_service_pkg --dependencies rclcpp tutorial_interfaces
```

#### 第二步：编写服务端 (Server)
新建 `src/cpp_service_pkg/src/server.cpp`：
```cpp
#include "rclcpp/rclcpp.hpp"
#include "tutorial_interfaces/srv/add_two_ints.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

// 回调函数：处理请求并赋值给响应
void add(const std::shared_ptr<tutorial_interfaces::srv::AddTwoInts::Request> request,
         std::shared_ptr<tutorial_interfaces::srv::AddTwoInts::Response> response)
{
  response->sum = request->a + request->b;
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "收到请求: a=%ld, b=%ld", request->a, request->b);
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "发送反馈: sum=%ld", response->sum);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("add_two_ints_server");

  // 创建服务：名称为 "add_two_ints"
  rclcpp::Service<tutorial_interfaces::srv::AddTwoInts>::SharedPtr service =
    node->create_service<tutorial_interfaces::srv::AddTwoInts>("add_two_ints", &add);

  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "服务端已启动，等待请求...");
  
  rclcpp::spin(node);
  rclcpp::shutdown();
}
```

#### 第三步：编写客户端 (Client)
**特别注意**：ROS 2 客户端强烈建议使用 **异步调用 (Async)**，以防止死锁。

新建 `src/cpp_service_pkg/src/client.cpp`：
```cpp
#include "rclcpp/rclcpp.hpp"
#include "tutorial_interfaces/srv/add_two_ints.hpp"

using namespace std::chrono_literals;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  if (argc != 3) {
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "用法: ros2 run cpp_service_pkg client X Y");
      return 1;
  }

  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("add_two_ints_client");
  
  // 创建客户端
  rclcpp::Client<tutorial_interfaces::srv::AddTwoInts>::SharedPtr client =
    node->create_client<tutorial_interfaces::srv::AddTwoInts>("add_two_ints");

  // 1. 构建请求数据
  auto request = std::make_shared<tutorial_interfaces::srv::AddTwoInts::Request>();
  request->a = atoll(argv[1]);
  request->b = atoll(argv[2]);

  // 2. 等待服务上线 (如果服务端没开，这里会一直等)
  while (!client->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "等待被中断，退出。");
      return 0;
    }
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "服务未上线，正在等待...");
  }

  // 3. 发送异步请求
  auto result_future = client->async_send_request(request);
  
  // 4. 等待结果 (spin_until_future_complete)
  if (rclcpp::spin_until_future_complete(node, result_future) == rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "计算结果: %ld", result_future.get()->sum);
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "服务调用失败");
  }

  rclcpp::shutdown();
  return 0;
}
```

#### 第四步：配置 CMakeLists.txt
打开 `src/cpp_service_pkg/CMakeLists.txt`，在 `find_package` 后添加以下内容：

```cmake
# 添加服务端可执行文件
add_executable(server src/server.cpp)
ament_target_dependencies(server rclcpp tutorial_interfaces)

# 添加客户端可执行文件
add_executable(client src/client.cpp)
ament_target_dependencies(client rclcpp tutorial_interfaces)

# 安装规则
install(TARGETS
  server
  client
  DESTINATION lib/${PROJECT_NAME}
)
```

#### 第五步：编译与运行
```bash
cd ~/ros2_ws
colcon build --packages-select cpp_service_pkg
```

*   **终端 1 (服务端):**
    ```bash
    source install/setup.bash
    ros2 run cpp_service_pkg server
    ```
*   **终端 2 (客户端):**
    ```bash
    source install/setup.bash
    # 发送请求计算 2 + 3
    ros2 run cpp_service_pkg client 2 3
    ```

---

### 4. Python 实现服务通信

#### 第一步：创建功能包
```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python py_service_pkg --dependencies rclpy tutorial_interfaces
```

#### 第二步：编写服务端
新建 `src/py_service_pkg/py_service_pkg/server.py`：
```python
import rclpy
from rclpy.node import Node
from tutorial_interfaces.srv import AddTwoInts

class MinimalService(Node):
    def __init__(self):
        super().__init__('minimal_service')
        self.srv = self.create_service(AddTwoInts, 'add_two_ints', self.add_two_ints_callback)
        self.get_logger().info("服务端已启动")

    def add_two_ints_callback(self, request, response):
        response.sum = request.a + request.b
        self.get_logger().info('收到请求: a=%d b=%d' % (request.a, request.b))
        return response

def main():
    rclpy.init()
    service = MinimalService()
    try:
        rclpy.spin(service)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()
```

#### 第三步：编写客户端
新建 `src/py_service_pkg/py_service_pkg/client.py`：
```python
import sys
import rclpy
from rclpy.node import Node
from tutorial_interfaces.srv import AddTwoInts

class MinimalClientAsync(Node):
    def __init__(self):
        super().__init__('minimal_client_async')
        self.cli = self.create_client(AddTwoInts, 'add_two_ints')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('服务未上线，等待中...')
        self.req = AddTwoInts.Request()

    def send_request(self, a, b):
        self.req.a = a
        self.req.b = b
        self.future = self.cli.call_async(self.req)
        rclpy.spin_until_future_complete(self, self.future)
        return self.future.result()

def main():
    rclpy.init()
    client = MinimalClientAsync()
    
    # 获取命令行参数
    if len(sys.argv) < 3:
        print("用法: ros2 run py_service_pkg client X Y")
        return

    response = client.send_request(int(sys.argv[1]), int(sys.argv[2]))
    client.get_logger().info('计算结果: %d' % response.sum)
    client.destroy_node()
    rclpy.shutdown()
```

#### 第四步：配置 setup.py
打开 `src/py_service_pkg/setup.py`，修改 `entry_points`：

```python
    entry_points={
        'console_scripts': [
            'server = py_service_pkg.server:main',
            'client = py_service_pkg.client:main',
        ],
    },
```


#### 第五步：编译与运行

**1. 编译工作空间**
回到工作空间根目录，编译刚才创建的 Python 功能包：
```bash
cd ~/ros2_ws
colcon build --packages-select py_service_pkg
```

**2. 运行服务端 (Server)**
打开**终端 1**，加载环境并启动服务端节点：
```bash
cd ~/ros2_ws
source install/setup.bash
# 启动服务端
ros2 run py_service_pkg server
```
*预期输出：*
`[INFO] [minimal_service]: 服务端已启动`

**3. 运行客户端 (Client)**
打开**终端 2**，加载环境并运行客户端节点（发送请求计算 2 + 3）：
```bash
cd ~/ros2_ws
source install/setup.bash
# 语法：ros2 run <包名> <客户端节点> <参数1> <参数2>
ros2 run py_service_pkg client 2 3
```

*预期输出（终端 2 - 客户端）：*
`[INFO] [minimal_client_async]: 计算结果: 5`

*预期输出（终端 1 - 服务端）：*
`[INFO] [minimal_service]: 收到请求: a=2 b=3`



---

## 2.3 参数 (Parameters)

### 1. 参数通信原理

在 ROS 2 中，参数主要用于**节点的配置**（例如：设置机器人的移动速度、摄像头的分辨率、串口号等）。

**核心区别**：ROS 1 有一个全局的参数服务器（Parameter Server），而 **ROS 2 的参数直接存储在每个节点内部**。
*   每个节点维护自己的参数。
*   外部工具通过服务调用来读写节点的参数。

```mermaid
graph LR
    User[用户/Launch文件] -- 设置参数(Set) --> Node((ROS2节点))
    Node -- 存储值 --> Memory[节点内存]
    Node -- 获取参数(Get) --> User
```

---

### 2. 动手实践：参数编程 (Python)

**目标**：创建一个节点，内部有一个 `my_str` 参数。我们将在节点运行时，通过命令行动态修改这个字符串，观察节点行为的变化。

#### 第一步：创建功能包
```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python py_param_pkg --dependencies rclpy
```

#### 第二步：编写代码
新建 `src/py_param_pkg/py_param_pkg/param_node.py`：

```python
import rclpy
from rclpy.node import Node

class ParamNode(Node):
    def __init__(self):
        super().__init__('param_node')
        
        # 1. 声明参数 (必须先声明才能使用)
        # 参数名: 'my_str', 默认值: 'Hello World'
        self.declare_parameter('my_str', 'Hello World')
        self.declare_parameter('my_int', 10)

        # 创建定时器，每 1 秒打印一次当前参数值
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        # 2. 获取参数当前的值
        my_str_param = self.get_parameter('my_str').get_parameter_value().string_value
        
        self.get_logger().info('当前参数值: %s' % my_str_param)

def main():
    rclpy.init()
    node = ParamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()
```

#### 第三步：配置 setup.py
修改 `src/py_param_pkg/setup.py`：

```python
    entry_points={
        'console_scripts': [
            'param_node = py_param_pkg.param_node:main',
        ],
    },
```

#### 第四步：编译与运行
```bash
cd ~/ros2_ws
colcon build --packages-select py_param_pkg
source install/setup.bash

# 运行节点
ros2 run py_param_pkg param_node
```

#### 第五步：动态修改参数验证
**保持上面的节点运行**，打开一个新的终端：

1.  **查看参数列表**：
    ```bash
    ros2 param list
    ```
    你会看到 `/param_node` 下面有 `my_str` 等参数。

2.  **动态修改参数**：
    ```bash
    ros2 param set /param_node my_str "Seeed Studio"
    ```

3.  **观察第一个终端**：
    你会发现日志输出立刻变了：
    `[INFO] [param_node]: 当前参数值: Seeed Studio`

这证明了我们成功在运行时动态配置了节点。

---

## 2.4 动作通信 (Action Communication)

### 1. 动作通信原理

动作通信是建立在 **话题 (Topic) + 服务 (Service)** 之上的高层通信机制，专门用于**耗时较长**的任务（比如：导航到目标点、机械臂抓取、旋转指定角度）。

与服务的“一问一答、期间无法获知进度、无法中途取消”不同，动作通信包含四个关键要素：

*   **Goal (目标)**：客户端发出的任务目标（例如：导航到坐标 (2.0, 3.0)）。
*   **Feedback (反馈)**：服务端在执行过程中**持续**回报进度（例如：当前剩余距离）。
*   **Result (结果)**：任务结束后返回的最终结果（例如：导航成功/失败）。
*   **Cancel (取消)**：客户端可以在执行过程中请求取消任务。

<p align="center">
  <a href="https://docs.ros.org/en/humble/Tutorials/Intermediate/Writing-an-Action-Server-Client/Cpp.html">
    <img src="https://docs.ros.org/en/humble/_images/Action-SingleActionClient.gif" alt="ros2_action_gif" width="500">
  </a>
</p>

> **通俗理解：** 话题像“收音机”，服务像“点外卖”，而动作像“点外卖后可以看到骑手实时位置”：你下单（Goal），商家接单（Goal Response），骑手位置不断更新（Feedback），最终送达（Result），期间你还可以取消订单（Cancel）。

**三种通信方式对比：**

| 特性 | Topic (话题) | Service (服务) | Action (动作) |
| :--- | :--- | :--- | :--- |
| 通信模型 | 发布 / 订阅 | 请求 / 响应 | 目标 / 反馈 / 结果 |
| 是否阻塞 | 否 | 是（等待响应） | 否（异步执行） |
| 执行中反馈 | 无 | 无 | **有**（持续反馈） |
| 中途取消 | 无 | 不支持 | **支持** |
| 典型场景 | 传感器数据、状态广播 | 快速计算、开关设备 | 导航、抓取等长耗时任务 |

**一次完整的动作调用流程：**

```mermaid
sequenceDiagram
    participant C as Client (客户端)
    participant S as Server (服务端)
    C->>S: 发送目标 (Goal)
    S-->>C: 接受 / 拒绝 (Goal Response)
    loop 执行过程中
        S-->>C: 持续反馈 (Feedback)
    end
    S-->>C: 最终结果 (Result)
    C->>S: 取消请求 (Cancel, 可选)
```

---

### 2. 前置准备：创建自定义 Action 接口

和自定义服务一样，动作也需要先定义 `.action` 接口文件。我们直接在第 2.2 节创建的 `tutorial_interfaces` 包中扩展。

1.  **创建 action 目录**：
    ```bash
    cd ~/ros2_ws/src/tutorial_interfaces
    mkdir -p action
    ```

2.  **定义动作文件**：
    创建 `tutorial_interfaces/action/Fibonacci.action`，内容如下：
    ```text
    # 目标：客户端请求计算多少个斐波那契数
    int32 order
    ---
    # 结果：任务完成后返回的完整序列
    int32[] sequence
    ---
    # 反馈：执行过程中持续返回的中间序列
    int32[] partial_sequence
    ```
    *(说明：`.action` 文件用两个 `---` 分隔成三段，顺序依次为：目标、结果、反馈)*

3.  **修改 `CMakeLists.txt`**：
    在原有 `rosidl_generate_interfaces` 中追加 action 文件，并导出运行时依赖：
    ```cmake
    find_package(rosidl_default_generators REQUIRED)

    rosidl_generate_interfaces(${PROJECT_NAME}
      "srv/AddTwoInts.srv"
      "action/Fibonacci.action"
    )

    ament_export_dependencies(rosidl_default_runtime)
    ```

4.  **修改 `package.xml`**（若第 2.2 节已添加则跳过）：
    ```xml
    <build_depend>rosidl_default_generators</build_depend>
    <exec_depend>rosidl_default_runtime</exec_depend>
    <member_of_group>rosidl_interface_packages</member_of_group>
    ```

5.  **编译接口包**（**这一步非常重要，否则后续代码找不到头文件**）：
    ```bash
    cd ~/ros2_ws
    colcon build --packages-select tutorial_interfaces
    source install/setup.bash
    ```

---

### 3. C++ 实现动作通信

**目标**：创建一个动作服务端，按目标 `order` 逐步计算斐波那契数列，并在执行过程中持续发布反馈；客户端发送目标后接收反馈和最终结果。

#### 第一步：创建功能包
```bash
cd ~/ros2_ws/src
# 动作通信需要额外依赖 rclcpp_action
ros2 pkg create --build-type ament_cmake cpp_action_pkg --dependencies rclcpp rclcpp_action tutorial_interfaces
```

#### 第二步：编写服务端 (Action Server)
新建 `src/cpp_action_pkg/src/action_server.cpp`：
```cpp
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tutorial_interfaces/action/fibonacci.hpp"

class FibonacciActionServer : public rclcpp::Node
{
public:
  using Fibonacci = tutorial_interfaces::action::Fibonacci;
  using GoalHandleFibonacci = rclcpp_action::ServerGoalHandle<Fibonacci>;

  FibonacciActionServer() : Node("fibonacci_action_server")
  {
    using namespace std::placeholders;
    // 创建动作服务端：名称 "fibonacci"
    // 分别绑定：处理目标、处理取消、处理已接受的目标
    action_server_ = rclcpp_action::create_server<Fibonacci>(
      this, "fibonacci",
      std::bind(&FibonacciActionServer::handle_goal, this, _1, _2),
      std::bind(&FibonacciActionServer::handle_cancel, this, _1),
      std::bind(&FibonacciActionServer::handle_accepted, this, _1));

    RCLCPP_INFO(this->get_logger(), "动作服务端已启动，等待目标...");
  }

private:
  rclcpp_action::Server<Fibonacci>::SharedPtr action_server_;

  // 1. 收到目标请求：决定接受还是拒绝
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const Fibonacci::Goal> goal)
  {
    (void)uuid;
    RCLCPP_INFO(this->get_logger(), "收到目标请求: order=%d", goal->order);
    if (goal->order <= 0) {
      RCLCPP_WARN(this->get_logger(), "order 非法，拒绝目标");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // 2. 收到取消请求
  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleFibonacci> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_INFO(this->get_logger(), "收到取消请求");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // 3. 目标被接受后，交给独立线程执行，避免阻塞执行器
  void handle_accepted(const std::shared_ptr<GoalHandleFibonacci> goal_handle)
  {
    using namespace std::placeholders;
    std::thread{std::bind(&FibonacciActionServer::execute, this, _1), goal_handle}.detach();
  }

  // 4. 真正执行任务：循环计算 + 发布反馈
  void execute(const std::shared_ptr<GoalHandleFibonacci> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "开始执行目标...");
    rclcpp::Rate loop_rate(1);  // 1 Hz，方便观察反馈过程

    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<Fibonacci::Feedback>();
    auto & sequence = feedback->partial_sequence;
    sequence.push_back(0);
    sequence.push_back(1);

    auto result = std::make_shared<Fibonacci::Result>();

    for (int i = 1; (i < goal->order) && rclcpp::ok(); ++i) {
      // 每次循环检查是否被取消
      if (goal_handle->is_canceling()) {
        result->sequence = sequence;
        goal_handle->canceled(result);
        RCLCPP_INFO(this->get_logger(), "目标已取消");
        return;
      }
      sequence.push_back(sequence[i] + sequence[i - 1]);
      goal_handle->publish_feedback(feedback);
      RCLCPP_INFO(this->get_logger(), "发布反馈: 序列长度 %zu", sequence.size());
      loop_rate.sleep();
    }

    if (rclcpp::ok()) {
      result->sequence = sequence;
      goal_handle->succeed(result);  // 标记成功并返回结果
      RCLCPP_INFO(this->get_logger(), "目标执行完成");
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FibonacciActionServer>());
  rclcpp::shutdown();
  return 0;
}
```

#### 第三步：编写客户端 (Action Client)
新建 `src/cpp_action_pkg/src/action_client.cpp`：
```cpp
#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tutorial_interfaces/action/fibonacci.hpp"

using Fibonacci = tutorial_interfaces::action::Fibonacci;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  if (argc != 2) {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "用法: ros2 run cpp_action_pkg action_client <order>");
    return 1;
  }

  auto node = rclcpp::Node::make_shared("fibonacci_action_client");
  auto action_client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");

  // 1. 等待动作服务端上线
  if (!action_client->wait_for_action_server(std::chrono::seconds(10))) {
    RCLCPP_ERROR(node->get_logger(), "动作服务端未上线，退出。");
    rclcpp::shutdown();
    return 1;
  }

  // 2. 构建目标
  auto goal_msg = Fibonacci::Goal();
  goal_msg.order = std::atoi(argv[1]);

  // 3. 配置反馈回调：每收到一次反馈就打印一次
  auto send_goal_options = rclcpp_action::Client<Fibonacci>::SendGoalOptions();
  send_goal_options.feedback_callback =
    [](rclcpp_action::ClientGoalHandle<Fibonacci>::SharedPtr,
       const std::shared_ptr<const Fibonacci::Feedback> feedback) {
      std::string seq;
      for (const auto & n : feedback->partial_sequence) {
        seq += std::to_string(n) + " ";
      }
      RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "收到反馈: %s", seq.c_str());
    };

  // 4. 异步发送目标
  RCLCPP_INFO(node->get_logger(), "发送目标: order=%d", goal_msg.order);
  auto goal_handle_future = action_client->async_send_goal(goal_msg, send_goal_options);

  // 5. 等待服务端接受或拒绝目标
  if (rclcpp::spin_until_future_complete(node, goal_handle_future) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "发送目标失败");
    rclcpp::shutdown();
    return 1;
  }

  auto goal_handle = goal_handle_future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(node->get_logger(), "目标被服务端拒绝");
    rclcpp::shutdown();
    return 1;
  }
  RCLCPP_INFO(node->get_logger(), "目标已被接受，等待执行结果...");

  // 6. 等待最终结果（等待期间仍会持续收到反馈）
  auto result_future = action_client->async_get_result(goal_handle);
  if (rclcpp::spin_until_future_complete(node, result_future) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_ERROR(node->get_logger(), "获取结果失败");
    rclcpp::shutdown();
    return 1;
  }

  auto result = result_future.get();
  if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
    std::string seq;
    for (const auto & n : result.result->sequence) {
      seq += std::to_string(n) + " ";
    }
    RCLCPP_INFO(node->get_logger(), "最终结果: %s", seq.c_str());
  } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
    RCLCPP_WARN(node->get_logger(), "目标已取消");
  } else {
    RCLCPP_ERROR(node->get_logger(), "目标执行失败");
  }

  rclcpp::shutdown();
  return 0;
}
```

#### 第四步：配置 CMakeLists.txt
打开 `src/cpp_action_pkg/CMakeLists.txt`，在 `find_package` 后添加以下内容：

```cmake
# 添加动作服务端可执行文件
add_executable(action_server src/action_server.cpp)
ament_target_dependencies(action_server rclcpp rclcpp_action tutorial_interfaces)

# 添加动作客户端可执行文件
add_executable(action_client src/action_client.cpp)
ament_target_dependencies(action_client rclcpp rclcpp_action tutorial_interfaces)

# 安装规则
install(TARGETS
  action_server
  action_client
  DESTINATION lib/${PROJECT_NAME}
)
```

#### 第五步：编译与运行
```bash
cd ~/ros2_ws
colcon build --packages-select cpp_action_pkg
```

*   **终端 1 (服务端):**
    ```bash
    source install/setup.bash
    ros2 run cpp_action_pkg action_server
    ```
*   **终端 2 (客户端):**
    ```bash
    source install/setup.bash
    # 请求计算 order=8 的斐波那契数列
    ros2 run cpp_action_pkg action_client 8
    ```

*预期输出（终端 2 - 客户端）：*
```
[INFO] [fibonacci_action_client]: 发送目标: order=8
[INFO] [fibonacci_action_client]: 目标已被接受，等待执行结果...
[INFO] [rclcpp]: 收到反馈: 0 1 1
[INFO] [rclcpp]: 收到反馈: 0 1 1 2
...
[INFO] [fibonacci_action_client]: 最终结果: 0 1 1 2 3 5 8 13
```

---

### 4. Python 实现动作通信

#### 第一步：创建功能包
```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python py_action_pkg --dependencies rclpy tutorial_interfaces
```

#### 第二步：编写服务端
新建 `src/py_action_pkg/py_action_pkg/action_server.py`：
```python
import time
import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from tutorial_interfaces.action import Fibonacci

class FibonacciActionServer(Node):
    def __init__(self):
        super().__init__('fibonacci_action_server')
        # 创建动作服务端：类型 Fibonacci，名称 'fibonacci'
        self._action_server = ActionServer(
            self, Fibonacci, 'fibonacci', self.execute_callback)
        self.get_logger().info("动作服务端已启动，等待目标...")

    def execute_callback(self, goal_handle):
        self.get_logger().info('开始执行目标...')

        # 组装反馈消息
        feedback_msg = Fibonacci.Feedback()
        feedback_msg.partial_sequence = [0, 1]

        for i in range(1, goal_handle.request.order):
            feedback_msg.partial_sequence.append(
                feedback_msg.partial_sequence[i] + feedback_msg.partial_sequence[i - 1])
            self.get_logger().info(
                '发布反馈: {0}'.format(feedback_msg.partial_sequence))
            goal_handle.publish_feedback(feedback_msg)
            time.sleep(1)  # 模拟耗时任务

        # 标记任务成功，并返回最终结果
        goal_handle.succeed()
        result = Fibonacci.Result()
        result.sequence = feedback_msg.partial_sequence
        return result

def main():
    rclpy.init()
    node = FibonacciActionServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()
```

#### 第三步：编写客户端
新建 `src/py_action_pkg/py_action_pkg/action_client.py`：
```python
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from tutorial_interfaces.action import Fibonacci

class FibonacciActionClient(Node):
    def __init__(self):
        super().__init__('fibonacci_action_client')
        self._action_client = ActionClient(self, Fibonacci, 'fibonacci')

    def send_goal(self, order):
        # 1. 构建目标
        goal_msg = Fibonacci.Goal()
        goal_msg.order = order

        # 2. 等待服务端上线
        self.get_logger().info('等待动作服务端...')
        self._action_client.wait_for_server()

        # 3. 异步发送目标，并注册反馈回调
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    # 服务端是否接受目标
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('目标被拒绝')
            return
        self.get_logger().info('目标已被接受')
        # 请求最终结果
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    # 接收执行过程中的反馈
    def feedback_callback(self, feedback_msg):
        self.get_logger().info(
            '收到反馈: {0}'.format(feedback_msg.feedback.partial_sequence))

    # 接收最终结果
    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('最终结果: {0}'.format(result.sequence))

def main():
    rclpy.init()

    if len(sys.argv) < 2:
        print("用法: ros2 run py_action_pkg action_client <order>")
        return

    client = FibonacciActionClient()
    client.send_goal(int(sys.argv[1]))

    try:
        rclpy.spin(client)
    except KeyboardInterrupt:
        pass
    client.destroy_node()
    rclpy.shutdown()
```

#### 第四步：配置 setup.py
打开 `src/py_action_pkg/setup.py`，修改 `entry_points`：

```python
    entry_points={
        'console_scripts': [
            'action_server = py_action_pkg.action_server:main',
            'action_client = py_action_pkg.action_client:main',
        ],
    },
```

#### 第五步：编译与运行

**1. 编译工作空间**
```bash
cd ~/ros2_ws
colcon build --packages-select py_action_pkg
```

**2. 运行服务端 (Action Server)**
打开**终端 1**，加载环境并启动服务端节点：
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run py_action_pkg action_server
```
*预期输出：*
`[INFO] [fibonacci_action_server]: 动作服务端已启动，等待目标...`

**3. 运行客户端 (Action Client)**
打开**终端 2**，加载环境并运行客户端节点（发送 order=8 的目标）：
```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run py_action_pkg action_client 8
```

*预期输出（终端 2 - 客户端）：*
```
[INFO] [fibonacci_action_client]: 等待动作服务端...
[INFO] [fibonacci_action_client]: 目标已被接受
[INFO] [fibonacci_action_client]: 收到反馈: [0, 1, 1]
[INFO] [fibonacci_action_client]: 收到反馈: [0, 1, 1, 2]
...
[INFO] [fibonacci_action_client]: 最终结果: [0, 1, 1, 2, 3, 5, 8, 13]
```

*预期输出（终端 1 - 服务端）：*
```
[INFO] [fibonacci_action_server]: 开始执行目标...
[INFO] [fibonacci_action_server]: 发布反馈: [0, 1, 1]
...
```

> **说明：** 客户端在等待结果时不会阻塞其他节点，且服务端每 1 秒发布一次反馈，这正是动作通信区别于服务的核心能力。

---

### 5. ROS 2 动作常用命令

*   `ros2 action list`: 列出所有动作。
*   `ros2 action info /fibonacci`: 查看动作的客户端/服务端数量。
*   `ros2 interface show tutorial_interfaces/action/Fibonacci`: 查看动作接口的三段定义。
*   `ros2 action send_goal /fibonacci tutorial_interfaces/action/Fibonacci "{order: 5}" --feedback`: 通过命令行发送目标，并实时查看反馈。

> **提示：** 加了 `--feedback` 参数后，命令行客户端会持续打印服务端发布的反馈，直到收到最终结果。