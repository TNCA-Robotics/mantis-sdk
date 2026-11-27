// 示例功能：离线演示 protocol::LineReader 的逐字节分帧、超长行丢弃与非法控制字符恢复。
// 执行流程：依次送入分片 CRLF 正常帧、超长行、含非法字节行、后续正常帧 → 统计有效帧数与丢弃数。
// 输出说明：预期输出 2 条完整 JSON 行与 dropped=2；遇到非法或超长行后会自动丢弃至换行并恢复接收。
// 运行要求：纯离线运行，无需机械臂或守护进程；测试字节流全部在内存中构造。

#include <array>
#include <iostream>
#include <mantis/protocol.hpp>
#include <string>

int main() {
  // mantis::protocol::parse 在 JSON 语法非法时会抛出异常，统一在最外层捕获。
  try {
    // 第 1 步：构造模拟串口字节流（包含：拆分成两片的正常帧、超长脏行、非法控制字符行、恢复后的正常帧）
    mantis::protocol::LineReader reader;
    const std::array<std::string, 5> chunks{
        "{\"T\":210,\"ok\":",
        "true,\"code\":\"OK\"}\r\n",
        std::string(mantis::protocol::response_limit + 1, 'x') + "\n",
        std::string("bad") + char(1) + "line\n",
        "{\"T\":999,\"ok\":true,\"code\":\"OK\"}\n"};

    // 第 2 步：逐字节喂给 LineReader；每当收到完整合法行时，解析并打印该 JSON
    unsigned received = 0;
    for (const auto& chunk : chunks) {
      for (char byte : chunk) {
        if (const auto line = reader.push(byte)) {
          const auto json = mantis::protocol::parse(*line);
          ++received;
          std::cout << "收到完整行 " << received << "：" << json.dump() << '\n';
        }
      }
    }

    // 第 3 步：打印汇总结果，确认收到 2 行且丢弃 2 行异常数据
    std::cout << "完整行数量=" << received << " 丢弃行数(dropped)=" << reader.dropped() << '\n';
    if (received != 2 || reader.dropped() != 2) {
      std::cerr << "分帧或异常恢复结果不符合预期\n";
      return 1;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "操作失败：" << e.what() << '\n';
    return 1;
  }
}
