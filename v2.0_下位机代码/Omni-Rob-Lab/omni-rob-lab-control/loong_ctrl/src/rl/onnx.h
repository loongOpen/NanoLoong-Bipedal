/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人（上海）有限公司, https://www.openloong.net
Thanks for the open biped control project Nabo: https://github.com/tryingfly/nabo

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.

============ ***doc description @ yyp*** ============
onnxruntime封装，在线推理专用。
单输入/单输出用 in/out（旧策略）；多输入/多输出（LSTM/RNN 策略）用 inVec/outVec，
顺序与模型 graph 的输入/输出顺序一致，每路形状可用 setInputShape 覆盖。

=====================================================*/
#pragma once
#include"eigen.h"
#include<string>
#include<vector>
#include<cstdint>

namespace Onnx{
class onnxClass{
public:
	onnxClass();
	~onnxClass();
	bool init(const string& onnxFile, const string &name);
	// 单输入/单输出（旧策略继续用这两个）
	vecXf in,out;
	// 多输入/多输出（LSTM/RNN 策略用），下标 = 模型 graph 中的输入/输出序号
	std::vector<vecXf> inVec,outVec;
	// 覆盖某一路输入的形状，形状里 <=0 的维度按 1 处理；形状未变时开销可忽略（幂等）
	void setInputShape(const int idx, const std::vector<int64_t>& shape);
	int inputCount();
	int outputCount();
	// 释放 session，下一次 init 会重新从磁盘加载模型
	void reset();
	void run();
	const string &getName();
protected:
	class impClass;
	impClass &imp;
};


}//namespace
