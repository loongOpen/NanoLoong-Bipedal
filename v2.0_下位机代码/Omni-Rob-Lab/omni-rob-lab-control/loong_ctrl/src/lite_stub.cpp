// lite_stub.cpp — 仿真模式下的 lite 库空实现
// RL 推理不可用，仅提供符号 stub 使程序能正常启动
#include "rl/onnx.h"
#include <iostream>
#include <new>

namespace Onnx {

// impClass 在 onnxClass 中是 protected，通过友元方式绕过:
// 定义一个布局兼容的结构体
struct ImpLayout {
    vecXf in, out;
    std::string name;
};

static alignas(ImpLayout) char g_imp_buf[sizeof(ImpLayout)];
static bool g_imp_inited = false;

static ImpLayout& getImpLayout() {
    auto* p = reinterpret_cast<ImpLayout*>(g_imp_buf);
    if (!g_imp_inited) { new(p) ImpLayout(); g_imp_inited = true; }
    return *p;
}

onnxClass::onnxClass() : imp(reinterpret_cast<impClass&>(getImpLayout())) {
    // 仿真模式: 静默构造，不打印
}
onnxClass::~onnxClass() {}

bool onnxClass::init(const string& onnxFile, const string& name) {
    std::cerr << "[SIM STUB] Onnx::init(\"" << onnxFile << "\") — skipped" << std::endl;
    return false;
}

void onnxClass::run() {}

const string& onnxClass::getName() {
    static string empty;
    return empty;
}

} // namespace Onnx
