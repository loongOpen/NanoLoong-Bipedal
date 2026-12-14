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
多输入/多输出：按模型 graph 的输入/输出顺序自动建张量。
  in/out      —— 第 0 路（旧策略继续用，行为与之前一致）
  inVec/outVec—— 全部路数（LSTM/RNN 策略用，如 obs + est_h/act_h/est_c/act_c）
=====================================================*/
#include "onnx.h"
#include "iopack.h"
#include "onnxruntime/onnxruntime_cxx_api.h"
#include <sstream>
#include <iostream>
#include <cstdio>

namespace Onnx
{
	class onnxClass::impClass
	{
	public:
		impClass(onnxClass *omp);
		bool init(const string &onnxFile, const string &name);
		void reset();
		void setInputShape(const int idx, const std::vector<int64_t> &shape);
		int inputCount() { return (int)inNames.size(); }
		int outputCount() { return (int)outNames.size(); }
		void run();
		onnxClass &omp;
		string name;

		Ort::Session *ort = nullptr;
		// 多路输入/输出：名字、形状、元素数，顺序与模型 graph 一致
		std::vector<string> inNames, outNames;
		std::vector<std::vector<int64_t>> inShapes, outShapes;
		std::vector<int> inElems, outElems;
		std::vector<const char *> inNamePtrs, outNamePtrs;
		std::vector<Ort::Value> inTensors, outTensors;
		bool vecMode = false; // setInputShape 置位：即使模型只有 1 路输入也走 inVec
		Ort::RunOptions runOpts;
	};
	onnxClass::impClass::impClass(onnxClass *omp) : omp(*omp), runOpts(nullptr)
	{
	}
	void onnxClass::impClass::reset()
	{
		inTensors.clear();
		outTensors.clear();
		if (ort)
		{
			delete ort;
			ort = nullptr;
		}
		inNames.clear();
		outNames.clear();
		inShapes.clear();
		outShapes.clear();
		inElems.clear();
		outElems.clear();
		inNamePtrs.clear();
		outNamePtrs.clear();
		omp.inVec.clear();
		omp.outVec.clear();
		omp.in.setZero();
		omp.out.setZero();
		vecMode = false;
	}
	void onnxClass::impClass::setInputShape(const int idx, const std::vector<int64_t> &shape)
	{
		vecMode = true;
		if (idx < 0 || idx >= (int)inShapes.size())
		{
			return;
		}
		if (inShapes[idx] == shape)
		{
			return; // 形状没变，直接返回（50Hz 每 tick 调用也不产生开销）
		}
		inShapes[idx] = shape;
		int elems = 1;
		for (auto d : shape)
		{
			elems *= (int)(d > 0 ? d : 1);
		}
		inElems[idx] = elems;
		if (idx < (int)omp.inVec.size() && omp.inVec[idx].size() != elems)
		{
			omp.inVec[idx].setZero(elems);
		}
		if (idx == 0 && omp.in.size() != elems)
		{
			omp.in.setZero(elems);
		}
	}
	bool onnxClass::impClass::init(const string &onnxFile, const string &name)
	{
		this->name = name;
		// Env 必须长生命周期：session 内部持有 env，局部 Env 析构后再推理会崩
		static Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "tinker");
		Ort::SessionOptions seOptions;
		seOptions.SetInterOpNumThreads(1);
		seOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
		if (!ort)
		{
			ort = new Ort::Session(env, onnxFile.c_str(), seOptions);
		}

		Ort::AllocatorWithDefaultOptions allocator;
		const int nIn = (int)ort->GetInputCount();
		const int nOut = (int)ort->GetOutputCount();

		inNames.assign(nIn, string());
		inShapes.assign(nIn, std::vector<int64_t>());
		inElems.assign(nIn, 0);
		outNames.assign(nOut, string());
		outShapes.assign(nOut, std::vector<int64_t>());
		outElems.assign(nOut, 0);

		for (int i = 0; i < nIn; i++)
		{
			inNames[i] = ort->GetInputNameAllocated(i, allocator).get();
			auto shape = ort->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
			for (auto &d : shape)
			{
				if (d <= 0)
				{
					d = 1; // 动态维（batch / seq）固定成 1
				}
			}
			inShapes[i] = shape;
			int elems = 1;
			for (auto d : shape)
			{
				elems *= (int)d;
			}
			inElems[i] = elems;
			printf("onnx input [%d] %-12s elems=%-6d shape=", i, inNames[i].c_str(), elems);
			for (auto d : shape)
			{
				printf("%lld ", (long long)d);
			}
			printf("\n");
		}

		for (int i = 0; i < nOut; i++)
		{
			outNames[i] = ort->GetOutputNameAllocated(i, allocator).get();
			auto shape = ort->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
			for (auto &d : shape)
			{
				if (d <= 0)
				{
					d = 1;
				}
			}
			outShapes[i] = shape;
			int elems = 1;
			for (auto d : shape)
			{
				elems *= (int)d;
			}
			outElems[i] = elems;
			printf("onnx output[%d] %-12s elems=%-6d shape=", i, outNames[i].c_str(), elems);
			for (auto d : shape)
			{
				printf("%lld ", (long long)d);
			}
			printf("\n");
		}

		omp.inVec.assign(nIn, vecXf());
		omp.outVec.assign(nOut, vecXf());
		for (int i = 0; i < nIn; i++)
		{
			omp.inVec[i].setZero(inElems[i]);
		}
		for (int i = 0; i < nOut; i++)
		{
			omp.outVec[i].setZero(outElems[i]);
		}
		// 第 0 路同时映射到旧接口 in/out
		omp.in.setZero(inElems[0]);
		omp.out.setZero(outElems[0]);

		inNamePtrs.assign(nIn, nullptr);
		outNamePtrs.assign(nOut, nullptr);
		for (int i = 0; i < nIn; i++)
		{
			inNamePtrs[i] = inNames[i].c_str();
		}
		for (int i = 0; i < nOut; i++)
		{
			outNamePtrs[i] = outNames[i].c_str();
		}

		printf("onnx init ok: %s (%d in / %d out)\n", onnxFile.c_str(), nIn, nOut);
		return 1;
	}
	void onnxClass::impClass::run()
	{
		const size_t nIn = inNames.size();
		const size_t nOut = outNames.size();
		if (nIn == 0 || nOut == 0)
		{
			throw runtime_error("onnx 未初始化或模型无输入/输出！");
		}

		auto memInfo = Ort::MemoryInfo::CreateCpu(OrtDeviceAllocator, OrtMemTypeCPU);

		// 每路输入的数据源：多路模型用 inVec；单路模型且没调过 setInputShape 时沿用 in（兼容旧策略）
		inTensors.clear();
		inTensors.reserve(nIn);
		for (size_t i = 0; i < nIn; i++)
		{
			vecXf *src = nullptr;
			if (i == 0 && !vecMode && omp.in.size() == inElems[0])
			{
				src = &omp.in;
			}
			else if (i < omp.inVec.size() && omp.inVec[i].size() == inElems[i])
			{
				src = &omp.inVec[i];
			}
			if (src == nullptr)
			{
				stringstream ss;
				ss << "onnx输入size不匹配！第" << i << "路(" << inNames[i] << ")要求size=" << inElems[i]
				   << "，传入in.size=" << omp.in.size()
				   << " inVec[" << i << "].size=" << (i < omp.inVec.size() ? (int)omp.inVec[i].size() : -1);
				throw runtime_error(ss.str());
			}
			inTensors.emplace_back(Ort::Value::CreateTensor<float>(
				memInfo, src->data(), (size_t)inElems[i], inShapes[i].data(), inShapes[i].size()));
		}

		outTensors.clear();
		outTensors.reserve(nOut);
		for (size_t i = 0; i < nOut; i++)
		{
			if (omp.outVec[i].size() != outElems[i])
			{
				omp.outVec[i].setZero(outElems[i]);
			}
			outTensors.emplace_back(Ort::Value::CreateTensor<float>(
				memInfo, omp.outVec[i].data(), (size_t)outElems[i], outShapes[i].data(), outShapes[i].size()));
		}

		ort->Run(runOpts, inNamePtrs.data(), inTensors.data(), nIn, outNamePtrs.data(), outTensors.data(), nOut);

		// 第 0 路输出同步回旧接口，旧策略继续读 out
		omp.out = omp.outVec[0];
	}
	// =======================================
	onnxClass::onnxClass() : imp(*new impClass(this)) {}
	bool onnxClass::init(const string &onnxFile, const string &name)
	{
		return imp.init(onnxFile, name);
	}
	void onnxClass::reset()
	{
		imp.reset();
	}
	void onnxClass::setInputShape(const int idx, const std::vector<int64_t> &shape)
	{
		imp.setInputShape(idx, shape);
	}
	int onnxClass::inputCount()
	{
		return imp.inputCount();
	}
	int onnxClass::outputCount()
	{
		return imp.outputCount();
	}
	void onnxClass::run()
	{
		imp.run();
	}
	const string &onnxClass::getName()
	{
		return imp.name;
	}
	onnxClass::~onnxClass()
	{
		if (imp.ort)
		{
			delete imp.ort;
		}
		delete &imp;
	}
} // namespace
