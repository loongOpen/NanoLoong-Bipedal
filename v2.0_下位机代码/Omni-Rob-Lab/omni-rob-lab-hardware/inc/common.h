/* Copyright 2025 人形机器人（上海）有限公司
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 * Designed and built with love @zhihu by @cjrcl.
 */

#pragma once

#include <atomic>
#include <cmath>

namespace DriverSDK{
float const Pi = std::acos(-1);

void print(unsigned char const* data, int const length);
unsigned short single2half(float const f);
float half2single(unsigned short const u);
int quadchar2int(unsigned char const* qc);
int quadchar2int_(unsigned char const* qc);
float quadchar2float(unsigned char const* qc);
float quadchar2float_(unsigned char const* qc);
void adjustCPU(int* const cpu, int const processor);

class SwapNode{
public:
    unsigned char* memPtr;
    SwapNode* previous;
    SwapNode* next;
    explicit SwapNode(int const size);
    ~SwapNode();
};

class SwapList{
public:
    std::atomic<SwapNode*> nodePtr;
    explicit SwapList(int const size);
    void advanceNodePtr();
    void copyTo(unsigned char* const domainPtr, int const domainSize);
    void copyFrom(unsigned char const* domainPtr, int const domainSize);
    ~SwapList();
};
}