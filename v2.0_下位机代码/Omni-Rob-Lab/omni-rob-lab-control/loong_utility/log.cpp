/*
Copyright 2025 人形机器人（上海）有限公司, https://www.openloong.net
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

=====================================================*/
#include "log.h"
#include "quill/Quill.h"
#include "unistd.h"
#include <cerrno>
#include <sys/stat.h>
#include "iopack.h"
#include <filesystem>

namespace Log
{
	static void ensureDirExists(const string &dir_with_slash)
	{
		string dir = dir_with_slash;
		while (!dir.empty() && (dir.back() == '/' || dir.back() == '\\'))
		{
			dir.pop_back();
		}
		if (dir.empty())
		{
			return;
		}

		if (::mkdir(dir.c_str(), 0775) != 0 && errno != EEXIST)
		{
			cout << "!! log 无法创建目录: " << dir << " errno=" << errno << "\n";
		}
	}

	class logClass::impClass
	{
	public:
		~impClass()
		{
			quill::flush();
			if (ql)
			{
				quill::remove_logger(ql);
				ql = nullptr;
			}
		}
		quill::Logger *ql = nullptr;
		void init(const string &suffix);
		void creatNewFile();
		stringstream prefix;
		bool notInited = 1;
		int fileNum = 0, lineCnt = 0;
		int maxLineNum = 180000; // 100hz时30min一个文件
	};
	// ========================
	// void logClass::impClass::init(const string &suffix)
	// {
	// 	if (!notInited)
	// 	{
	// 		return;
	// 	}
	// 	notInited = 0;
	// 	bool found = 0;
	// 	string dir;

	// 	dir = "log/";

	// 	ensureDirExists(dir);

	// 	time_t t;
	// 	time(&t);
	// 	struct tm *tt = localtime(&t);
	// 	char name[128]{};
	// 	strftime(name, 128, "log_%Y%m%d_%H%M%S_", tt);
	// 	prefix << dir << name << suffix;
	// 	quill::start();
	// }

	void logClass::impClass::init(const std::string &suffix)
	{
		if (!notInited)
		{
			return;
		}
		notInited = 0;

		std::string dir = "log/";
		ensureDirExists(dir);

		// 设置基础前缀（不含编号），例如 "log/my_robot"
		prefix.str("");
		prefix << dir << suffix;

		// 扫描目录，找出最大的编号 N，使得存在文件: prefix + "_" + N + ".txt"
		int max_num = -1;
		try
		{
			for (const auto &entry : std::filesystem::directory_iterator(dir))
			{
				if (!entry.is_regular_file())
					continue;

				std::string filename = entry.path().filename().string(); // e.g., "my_robot_5.txt"
				std::string expected_prefix = suffix + "_";
				const std::string ext = ".txt";

				// 快速过滤：长度必须足够
				if (filename.length() <= expected_prefix.length() + ext.length())
					continue;
				// 检查前缀和后缀
				if (filename.substr(0, expected_prefix.length()) != expected_prefix)
					continue;
				if (filename.substr(filename.length() - ext.length()) != ext)
					continue;

				// 提取中间的数字字符串
				std::string num_str = filename.substr(
					expected_prefix.length(),
					filename.length() - expected_prefix.length() - ext.length());

				// 尝试转为整数
				try
				{
					size_t pos = 0;
					int num = std::stoi(num_str, &pos);
					// 确保整个字符串被解析（防止 "123abc" 被误认为 123）
					if (pos == num_str.length() && num >= 0)
					{
						if (num > max_num)
							max_num = num;
					}
				}
				catch (const std::exception &)
				{
					// 忽略无法解析的文件名
				}
			}
		}
		catch (const std::exception &e)
		{
			// 目录不存在或权限问题？不影响，从 0 开始
		}

		fileNum = max_num + 1; // 下一个文件编号
		quill::start();
	}

	// void logClass::impClass::creatNewFile()
	// {
	// 	stringstream ss;
	// 	if (fileNum >= 3)
	// 	{
	// 		ss << prefix.str() << "_" << fileNum - 3 << ".txt";
	// 		remove(ss.str().c_str());
	// 		ss.clear();
	// 		ss.str("");
	// 	}
	// 	ss << prefix.str() << "_" << fileNum << ".txt";
	// 	auto file_handler = quill::file_handler(ss.str());
	// 	file_handler->set_pattern("%(time)\t%(message)");
	// 	if (ql)
	// 	{
	// 		quill::remove_logger(ql);
	// 	}
	// 	ql = quill::create_logger(ss.str(), move(file_handler));
	// }

	void logClass::impClass::creatNewFile()
	{
		std::stringstream ss;
		// 自动清理：保留最近3个文件（fileNum-3 及更早的删除）
		if (fileNum >= 3)
		{
			ss.str("");
			ss << prefix.str() << "_" << (fileNum - 3) << ".txt";
			std::filesystem::remove(ss.str()); // 使用 std::filesystem::remove 更安全
		}

		// 创建新文件
		ss.str("");
		ss << prefix.str() << "_" << fileNum << ".txt";
		auto file_handler = quill::file_handler(ss.str());
		file_handler->set_pattern("%(time)\t%(message)");

		if (ql)
		{
			quill::remove_logger(ql);
		}
		ql = quill::create_logger(ss.str(), std::move(file_handler));
	}

	// =========================
	logClass::logClass() : imp(*new impClass()) {}
	void logClass::init(const string &suffix)
	{
		imp.init(suffix);
		imp.creatNewFile();
	}
	void logClass::log(const string &s)
	{
		if (imp.notInited)
		{
			throw runtime_error("log未初始化！请确保logClass的init正确调用！");
		}
		LOG_INFO(imp.ql, "{}", s);

		imp.lineCnt++;
		if (imp.lineCnt == imp.maxLineNum)
		{
			imp.fileNum++;
			imp.creatNewFile();
			imp.lineCnt = 0;
		}
	}
} // namespace
