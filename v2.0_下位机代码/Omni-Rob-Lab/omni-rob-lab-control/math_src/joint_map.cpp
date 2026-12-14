/*=========== ***doc description @ yyp*** ===========
踝关节中心为原点，z指向膝，先左后右
=====================================================*/
#include"joint_map.h"
#include"ankle.h"
#include"iopack.h"
#include"ini.h"
#include "base_struct.h"
#if ROBOT_LINGLOONG||ROBOT_LINGLOONG_RUNNING
namespace JntMap
{

    // impClass单例保证main前初始化
    class impClass
    {
    public:
        static impClass &instance()
        {
            static impClass singtn;
            return singtn;
        }
        void update(vecXf &pos, vecXf &vel, vecXf &tor);
        void dwdate(vecXf &pos, vecXf &vel, vecXf &tor);

    private:
        impClass();
        impClass(const impClass &) = delete;
        impClass &operator=(const impClass &) = delete;

        // Ini::iniClass ini;
        Jnt::ankleClass ankle[2]; // 左+右
        int drvNums;
    };
    impClass::impClass() : ankle{0, 0}
    {
        // ini.open("../config/driver.ini");
        drvNums = 4;
    }
    void impClass::update(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        if (pos.size() != drvNums || vel.size() != drvNums || tor.size() != drvNums)
        {
            throw runtime_error("joint map step(): 输入向量大小不匹配！");
        }
        ankle[0].setActMot(pos[1], pos[0],
                           vel[1], vel[0],
                           tor[1], tor[0]);
        ankle[0].getActAnk(pos[0], pos[1],
                           vel[0], vel[1],
                           tor[0], tor[1]);
        ankle[1].setActMot(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
        ankle[1].getActAnk(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
    }
    void impClass::dwdate(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        if (pos.size() != drvNums || vel.size() != drvNums || tor.size() != drvNums)
        {
            throw runtime_error("joint map step(): 输入向量大小不匹配！");
        }
        ankle[0].setTgtAnk(pos[0], pos[1],
                           vel[0], vel[1],
                           tor[0], tor[1]);
        ankle[0].getTgtMot(pos[1], pos[0],
                           vel[1], vel[0],
                           tor[1], tor[0]);
        ankle[1].setTgtAnk(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
        ankle[1].getTgtMot(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
    }
    // ==============================================
    void update(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        impClass::instance().update(pos, vel, tor);
    }
    void dwdate(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        impClass::instance().dwdate(pos, vel, tor);
    }
} // namespace
#else
namespace JntMap
{

    // impClass单例保证main前初始化
    class impClass
    {
    public:
        static impClass &instance()
        {
            static impClass singtn;
            return singtn;
        }
        void update(vecXf &pos, vecXf &vel, vecXf &tor);
        void dwdate(vecXf &pos, vecXf &vel, vecXf &tor);

    private:
        impClass();
        impClass(const impClass &) = delete;
        impClass &operator=(const impClass &) = delete;

        // Ini::iniClass ini;
        Jnt::ankleClass ankle[2]; // 左+右
        int drvNums;
    };
    impClass::impClass() : ankle{0, 0}
    {
        // ini.open("../config/driver.ini");
        drvNums = 4;
    }
    void impClass::update(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        if (pos.size() != drvNums || vel.size() != drvNums || tor.size() != drvNums)
        {
            throw runtime_error("joint map step(): 输入向量大小不匹配！");
        }
        ankle[0].setActMot(pos[1], pos[0],
                           vel[1], vel[0],
                           tor[1], tor[0]);
        ankle[0].getActAnk(pos[0], pos[1],
                           vel[0], vel[1],
                           tor[0], tor[1]);
        ankle[1].setActMot(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
        ankle[1].getActAnk(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
    }
    void impClass::dwdate(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        if (pos.size() != drvNums || vel.size() != drvNums || tor.size() != drvNums)
        {
            throw runtime_error("joint map step(): 输入向量大小不匹配！");
        }
        ankle[0].setTgtAnk(pos[0], pos[1],
                           vel[0], vel[1],
                           tor[0], tor[1]);
        ankle[0].getTgtMot(pos[1], pos[0],
                           vel[1], vel[0],
                           tor[1], tor[0]);
        ankle[1].setTgtAnk(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
        ankle[1].getTgtMot(pos[2], pos[3],
                           vel[2], vel[3],
                           tor[2], tor[3]);
    }
    // ==============================================
    void update(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        impClass::instance().update(pos, vel, tor);
    }
    void dwdate(vecXf &pos, vecXf &vel, vecXf &tor)
    {
        impClass::instance().dwdate(pos, vel, tor);
    }
} // namespace
#endif
