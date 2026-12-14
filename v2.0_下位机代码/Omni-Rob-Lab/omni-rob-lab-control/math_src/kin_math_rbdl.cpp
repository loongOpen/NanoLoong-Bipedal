#include "locomotion_header.h"
#if RUN_WEBOTS || 1
#include <Eigen/Dense>
#include "RobotModel.hpp"
#include "common.hpp"
#include "log_pinRefined.h"
#include <qpOASES.hpp>
RobotModel *_model_rbdl = new RobotModel();
// using namespace Eigen;
using namespace RigidBodyDynamics;
using namespace RigidBodyDynamics::Math;
struct modelStateData
{
    VectorXd _q;
    VectorXd _qdot;
};
using qpOASES::real_t;
using qpOASES::SQProblem;

template <typename T>
// static inline T clamp(T val, T lo, T hi) {
//     return (val < lo) ? lo : (val > hi) ? hi : val;
// }

inline double clamp_wbc(double x, double lo, double hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

// 工具：ZYX 欧拉→旋转；so(3)对数映射
static inline Eigen::Matrix3d eulZYX_to_R(double rz, double ry, double rx)
{
    Eigen::AngleAxisd Rz(rz, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ry(ry, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rx(rx, Eigen::Vector3d::UnitX());
    return (Rz * Ry * Rx).toRotationMatrix();
}
static inline Eigen::Vector3d so3Log(const Eigen::Matrix3d &R)
{
    double c = (R.trace() - 1.0) * 0.5;
    c = std::min(1.0, std::max(-1.0, c));
    double th = std::acos(c);
    if (th < 1e-6)
        return Eigen::Vector3d::Zero();
    Eigen::Vector3d w;
    w << R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1);
    w *= 0.5 / std::sin(th);
    return th * w;
}

// 将 Eigen 矩阵/向量拷贝为 qpOASES 所需的 row-major 数组
template <typename Mat>
static void eigenToRowMajorArray(const Mat &M, real_t *dst)
{
    const int r = (int)M.rows(), c = (int)M.cols();
    for (int i = 0; i < r; i++)
        for (int j = 0; j < c; j++)
            dst[i * c + j] = (real_t)M(i, j); // row-major
}
template <typename Vec>
static void eigenToArray(const Vec &v, real_t *dst)
{
    for (int i = 0; i < v.size(); i++)
        dst[i] = (real_t)v(i);
}

static inline Eigen::Vector3d rotErrBody_from_quat(const Eigen::Quaterniond &q_ref,
                                                   const Eigen::Quaterniond &q_cur)
{
    Eigen::Matrix3d Rr = q_ref.normalized().toRotationMatrix();
    Eigen::Matrix3d Rd = q_cur.normalized().toRotationMatrix();
    Eigen::Matrix3d Re = Rd.transpose() * Rr; // 体系里的误差
    double tr = (Re.trace() - 1.0) * 0.5;
    tr = std::max(-1.0, std::min(1.0, tr));
    double th = acos(tr);
    if (th < 1e-9)
        return Eigen::Vector3d::Zero();
    Eigen::Vector3d axis;
    axis << (Re(2, 1) - Re(1, 2)), (Re(0, 2) - Re(2, 0)), (Re(1, 0) - Re(0, 1));
    axis /= (2.0 * sin(th));
    return axis * th;
}

// -------------- 四元数辅助（无李群） --------------
Eigen::Quaterniond quatFromEulZYX(double roll, double pitch, double yaw)
{
    // ZYX: 先绕 Z 旋转 yaw，再绕 Y 旋转 pitch，最后绕 X 旋转 roll
    Eigen::AngleAxisd Az(yaw, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ay(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Ax(roll, Eigen::Vector3d::UnitX());
    Eigen::Quaterniond q = Az * Ay * Ax;
    return q.normalized();
}

static inline Eigen::Vector3d eulZYXFromQuat(const Eigen::Quaterniond &q)
{
    Eigen::Matrix3d R = q.normalized().toRotationMatrix();
    // ZYX: yaw(Z), pitch(Y), roll(X)
    Eigen::Vector3d eul;
    eul.y() = std::asin(-R(2, 0));
    double cy = std::cos(eul.y());
    if (std::abs(cy) < 1e-6)
    {
        eul.x() = 0.0;
        eul.z() = std::atan2(-R(0, 1), R(1, 1));
    }
    else
    {
        eul.x() = std::atan2(R(2, 1), R(2, 2));
        eul.z() = std::atan2(R(1, 0), R(0, 0));
    }
    return eul;
}
// 让四元数在同一半球，避免 slerp/差小角时跳变
static inline void makeSameHemisphere(Eigen::Quaterniond &qa, Eigen::Quaterniond &qb)
{
    if (qa.coeffs().dot(qb.coeffs()) < 0.0)
        qb.coeffs() = -qb.coeffs();
}
// 从旋转向量 dθ 生成增量四元数
static inline Eigen::Quaterniond quatFromRotVec(const Eigen::Vector3d &dtheta)
{
    double ang = dtheta.norm();
    if (ang < 1e-9)
        return Eigen::Quaterniond::Identity();
    Eigen::Vector3d axis = dtheta / ang;
    return Eigen::Quaterniond(Eigen::AngleAxisd(ang, axis));
}
// 从 q_a 到 q_b 的误差向量（角轴：angle*axis），仅用四元数
static inline Eigen::Vector3d quatErrorRotVec(const Eigen::Quaterniond &q_ref,
                                              const Eigen::Quaterniond &q_des)
{
    Eigen::Quaterniond qa = q_ref.normalized();
    Eigen::Quaterniond qb = q_des.normalized();
    makeSameHemisphere(qa, qb);
    Eigen::Quaterniond qerr = qa.conjugate() * qb; // ref -> des
    qerr.normalize();
    double w = qerr.w();
    Eigen::Vector3d v(qerr.x(), qerr.y(), qerr.z());
    double s = v.norm();
    if (s < 1e-12)
        return Eigen::Vector3d::Zero();
    // angle = 2*atan2(|v|, w), rotvec = angle * v/|v|
    double angle = 2.0 * std::atan2(s, w);
    return (angle / s) * v;
}

// 注意：NUM_DOF 在你的文件里已有定义（7）
static inline void debug_print_state(
    const Eigen::Vector3d &p_cur,
    const Eigen::Vector3d &pdes,
    const Eigen::Vector3d &v_cur,
    const Eigen::Vector3d &vdes,
    const Eigen::Vector3d &F,
    const Eigen::Matrix<double, 3, NUM_DOF> &Jv,
    const Eigen::Matrix<double, NUM_DOF, 1> &tau_vec)
{
    std::cout << "DEBUG cart_imp: p_cur = " << p_cur.transpose()
              << " p_des = " << pdes.transpose() << std::endl;
    std::cout << "DEBUG cart_imp: e = " << (pdes - p_cur).transpose()
              << " v_cur = " << v_cur.transpose()
              << " v_des = " << vdes.transpose() << std::endl;
    std::cout << "DEBUG cart_imp: F = " << F.transpose() << std::endl;
    std::cout << "DEBUG cart_imp: |Jv|_max = " << Jv.cwiseAbs().maxCoeff() << std::endl;
    std::cout << "DEBUG cart_imp: tau (before clamp) = " << tau_vec.transpose() << std::endl;
}

void rbdl_test(void)
{
    RobotModel *_model = new RobotModel();
    _model->PrintLinkList();
    struct modelStateData _state = {
        VectorXd::Zero(robot::num_q),
        VectorXd::Zero(robot::num_qdot)};
    double mass;
    Vec3 RPY, linkPos, linkOri, linkVel, linkAngVel;
    MatrixXd cJ, cI, cI_dwl, cenInerJac, Ag_kim, Ag_wensing, AgdotQdot_wensing, H;
    VectorXd L, comvel_2, L_wensing, qdot, G;
    Vec3 compos, comvel, linmomen_dwl;
    rbdl_Vec3 angmomen_dwl, compos_dwl, comvel_dwl;
    Mat3 World2BodyInRbdl, Body2WorldMyself;
    RPY << 0, 0, 0;
    Mat3 R = RotZ_Matrix(RPY[2]) * RotY_Matrix(RPY[1]) * RotX_Matrix(RPY[0]);
    MatrixXd R_6D = MatrixXd::Zero(6, 6);
    R_6D.block(0, 0, 3, 3) = R;
    R_6D.block(3, 3, 3, 3) = R;
    eigenQuaternion qua(R);
    _state._q << 0, 0, 0, qua.x(), qua.y(), qua.z(), // 6 for vitual
        0.1, 0., 0,                                  // dof num
        0, 0, 0,
        qua.w();
    // xyz rpy
    _state._qdot << 0, 0, 0, 0, 0, 0, // 6 for vitual
        0, 0, 0.,
        0, 0, 0; // dof num
    _model->UpdateSystem(_state._q, _state._qdot);

    _model->getCoMPosition(compos);
    _model->getCoMVelocity(comvel);
    _model->getAg_AgdotQdot(Ag_wensing, AgdotQdot_wensing);
    _model->getCentroidJacobian(cJ);
    _model->getCentroidInertia(cI);
    _model->getCentroidInertia_dwl(_state._q, cI_dwl);
    _model->getCentroidMatrix(Ag_kim);
    _model->getMassInertia(H);
    _model->getGravity(G);

    _model->getComState_dwl(_state._q, _state._qdot, mass, compos_dwl, comvel_dwl, angmomen_dwl);
    int link_end = _model->FindLinkId("arm4_link");
    std::cout << link_end << std::endl;
    _model->getPos(link_end, linkPos);
    std::cout << "epos:" << linkPos << std::endl;
    //    qdot.resize(NUM_DQ);
    //    //vel: rpy xyz joint
    //    qdot << _state._qdot.segment(3,3), _state._qdot.segment(0,3), _state._qdot.tail(12);
    //    L = Ag_kim * qdot;
    //    comvel_2 = cJ * qdot;
    //    linmomen_dwl = mass * comvel_dwl;
    //    L_wensing = Ag_wensing *  qdot;

    //    cout << "compos\n";
    //        cout << "kim\n" << compos.transpose() << endl;
    //        cout << "dwl\n" << compos_dwl.transpose() << endl;
    //    cout << "com linear vel\n";
    //        cout << "kim\n" << comvel.transpose() << endl;
    //        cout << "dwl\n" << comvel_dwl.transpose() << endl;
    //    cout << "com vel(Jcm * qdot)\n" << comvel_2.transpose() << endl;
    //    cout << "com ang momen\n";
    //        cout << "kim\n" << L.head(3).transpose() << endl;
    //        cout << "dwl\n" << angmomen_dwl.transpose() << endl;
    //        cout << "wensing\n" << L_wensing.head(3).transpose() << endl;
    //    cout << "com lin momen\n";
    //        cout << "kim\n" << L.tail(3) .transpose() << endl;
    //        cout << "dwl\n" << linmomen_dwl.transpose() << endl;
    //        cout << "wensing\n" << L_wensing.tail(3).transpose() << endl;
    //    cout << "centroidal inertia\n";
    //        cout << "kim\n" << cI<< endl;
    //        cout << "dwl\n" << cI_dwl << endl;
    //    cout << "Ag\n";
    //        cout << "kim\n" << Ag_kim.block(0,0,6,12) << endl;
    //        cout << "wensing\n" << Ag_wensing.block(0,0,6,12) << endl;

    cout << "gravity\n";
    cout << G.transpose() << endl;
}

static double clampd(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}
static double safe_acos(double x)
{
    return std::acos(clampd(x, -1.0, 1.0));
}

// 欧拉角转旋转矩阵，ZYX顺序
static Eigen::Matrix<double, 3, 3> eul2Rot(double roll, double pitch, double yaw)
{
    Eigen::Matrix<double, 3, 3> Rx, Ry, Rz;
    Rz << cos(yaw), -sin(yaw), 0,
        sin(yaw), cos(yaw), 0,
        0, 0, 1;
    Ry << cos(pitch), 0, sin(pitch),
        0, 1, 0,
        -sin(pitch), 0, cos(pitch);
    Rx << 1, 0, 0,
        0, cos(roll), -sin(roll),
        0, sin(roll), cos(roll);
    return Rz * Ry * Rx;
}

static Eigen::Vector3d Rot2eul(const Eigen::Matrix3d &R)
{
    // pitch = asin(-R(2,0))，夹取避免数值溢出
    double s = clampd(-R(2, 0), -1.0, 1.0);
    double pitch, roll, yaw;
    pitch = std::asin(s);

    // cos(pitch) 是否接近 0（万向节锁）
    if (std::abs(R(2, 0)) < 1.0 - 1e-9)
    {
        // 常规分解
        roll = std::atan2(R(2, 1), R(2, 2));
        yaw = std::atan2(R(1, 0), R(0, 0));
    }
    else
    {
        // Gimbal lock：pitch ≈ ±90°，设 roll=0，用替代公式求 yaw
        roll = 0.0;
        yaw = std::atan2(-R(0, 1), R(1, 1));
    }
    Eigen::Vector3d eul;
    eul[0] = roll;
    eul[1] = pitch;
    eul[2] = yaw;
    return eul;
}

END_POS rpyStepTowardsSlerp_ZYX(END_POS old_eul,
                                END_POS new_eul)
{
    Eigen::Quaterniond qa(eul2Rot(old_eul.x / 57.3, old_eul.y / 57.3, old_eul.z / 57.3));
    Eigen::Quaterniond qb(eul2Rot(new_eul.x / 57.3, new_eul.y / 57.3, new_eul.z / 57.3));
    END_POS out_eul;
    // —— 最短弧（双覆盖修正）+ 姿态夹角 θ（0..π） ——
    double dot = qa.dot(qb);
    if (dot < 0.0)
    {
        qb.coeffs() *= -1.0;
        dot = -dot;
    }
    dot = clampd(dot, -1.0, 1.0);        // 没有 std::clamp 就用你之前的 clampd
    double theta = 2.0 * std::acos(dot); // 弧度
    // —— 距离自适应的 slerp 比例：近→1，远→0.25（线性过渡） ——
    const double t_min = 0.2;
    const double theta_close = M_PI / 12.0; // 约 15°
    const double theta_far = M_PI / 3.0;    // 约 60°
    double t;
    if (theta <= theta_close)
    {
        t = 1.0;
    }
    else if (theta >= theta_far)
    {
        t = t_min;
    }
    else
    {
        double u = (theta_far - theta) / (theta_far - theta_close); // 1→0
        t = t_min + (1.0 - t_min) * u;
    }
    t = 1.0;
    Eigen::Quaterniond qn = qa.slerp(t, qb);
    Eigen::Vector3d rpy = Rot2eul(qn.toRotationMatrix());
    out_eul.x = rpy[0] * 57.3;
    out_eul.y = rpy[1] * 57.3;
    out_eul.z = rpy[2] * 57.3;
    out_eul.zz = 0.0;
    return out_eul;
}

float limit_rbdl(float x, float min, float max)
{
    if (x > max)
        return max;
    if (x < min)
        return min;
    return x;
}

int ik_rbdl(END_POS end_pos, END_POS end_att, float q_out[6], char sel) // input rad
{
    // 导入urdf模型，初始化数据容器
    // RobotModel* _model = new RobotModel();
    struct modelStateData _state = {
        VectorXd::Zero(robot::num_q),
        VectorXd::Zero(robot::num_qdot)};
    //    printf("%f %f %f | %f %f %f\n",end_pos.x,end_pos.y,end_pos.z,end_att.x,end_att.y,end_att.z);
    double mass;
    Vec3 RPY, linkPos, linkOri, linkVel, linkAngVel;
    MatrixXd cJ, cI, cI_dwl, cenInerJac, Ag_kim, Ag_wensing, AgdotQdot_wensing, H;
    VectorXd L, comvel_2, L_wensing, qdot, G;
    Vec3 compos, comvel, linmomen_dwl;
    rbdl_Vec3 angmomen_dwl, compos_dwl, comvel_dwl;
    Mat3 World2BodyInRbdl, Body2WorldMyself;
    RPY << 0, 0, 0;
    Mat3 R = RotZ_Matrix(RPY[2]) * RotY_Matrix(RPY[1]) * RotX_Matrix(RPY[0]);
    MatrixXd R_6D = MatrixXd::Zero(6, 6);
    R_6D.block(0, 0, 3, 3) = R;
    R_6D.block(3, 3, 3, 3) = R;
    eigenQuaternion qua(R);

    // auto l_ankle_Joint=model_biped.getJointId("arm4_joint");
    int link_end = _model_rbdl->FindLinkId("arm4_link");
    Eigen::Matrix3d Rdes;
    Rdes << 1, 0, 0,
        0, 1, 0,
        0, 0, 1; // note for the current URDF, the foot-end coordinate does NOT align with the one of the baselink
    Rdes = eul2Rot(end_att.x, end_att.y, end_att.z);
    // std::cout << Rdes << std::endl;
    Eigen::Vector3d Pdes;
    Pdes << end_pos.x, end_pos.y, end_pos.z; // for left leg
                                             // const pinocchio::SE3 oMdes(Rdes, Pdes);

    Eigen::Isometry3d oMdes = Eigen::Isometry3d::Identity(); // T_M3是一个4x4的矩阵
    oMdes.rotate(Rdes);
    oMdes.pretranslate(Pdes);
    //   std::cout<<"oMdes: "<<std::endl<<oMdes.matrix()<<std::endl;
    //    Eigen::Matrix4d T_M4 =  Eigen::Matrix4d::Identity();
    //    T_M4 = T_M3.matrix();
    //    std::cout<<"T_M4: "<<std::endl<<T_M4<<std::endl;

    Eigen::VectorXd q = Eigen::VectorXd::Zero(NUM_DOF);
    //    q[0]=robotwb.arm_base_height[sel];
    //    q[1]=robotwb.arm_q[sel][0];
    //    q[2]=robotwb.arm_q[sel][1];
    //    q[3]=robotwb.arm_q[sel][2];
    //    q[4]=robotwb.arm_q[sel][3];
    //    q[5]=robotwb.arm_q[sel][4];

    const double eps = 1e-4;
    const int IT_MAX = 300;
    const double DT = 8e-1;
    const double damp = 1e-1;

    Eigen::MatrixXd J(6, NUM_DOF);
    J.setZero();

    bool success = false;
    typedef Eigen::Matrix<double, 6, 1> Vector6d;
    Vector6d err;
    Eigen::VectorXd v(NUM_DOF);
    v.setZero(NUM_DOF);

    int itr_count{0};
    for (itr_count = 0; itr_count < IT_MAX; itr_count++)
    {

        _state._q << 0, 0, 0, qua.x(), qua.y(), qua.z(), // 6 for vitual
            q[0], q[1], q[2],                            // dof num
            q[3], q[4], q[5],
            qua.w();

        // xyz rpy
        _state._qdot << 0, 0, 0, 0, 0, 0, // 6 for vitual
            0, 0, 0.,
            0, 0, 0; // dof num
        _model_rbdl->UpdateSystem(_state._q, _state._qdot);
        // pinocchio::forwardKinematics(model_biped,data_biped,q);
        _model_rbdl->getPos(link_end, linkPos);
        _model_rbdl->getOri(link_end, linkOri);
        Eigen::Matrix3d Rnow;
        Eigen::Vector3d Pnow;
        Pnow[0] = linkPos[0];
        Pnow[1] = linkPos[1];
        Pnow[2] = linkPos[2];
        Rnow = eul2Rot(linkOri[0], linkOri[1], linkOri[2]);
        //        Eigen::Isometry3d  oMi=Eigen::Isometry3d::Identity();   // T_M3是一个4x4的矩阵
        //        oMi.rotate (Rnow);
        //        oMi.pretranslate (Pnow);

        Eigen::Matrix3d RCur = Rnow; // oMcur.rotation();
        Eigen::Vector3d pCur = Pnow; // oMcur.translation();
        //        cout<<"Rdes:"<<Rdes<<endl;
        //        cout<<"RCur:"<<RCur<<endl;

        Eigen::Matrix3d RErr = RCur.transpose() * Rdes;
        Eigen::Vector3d pErr = RCur.transpose() * (Pdes - pCur);

        err = pin_Refined::log6(RErr, pErr); // in joint frame
        if (err.norm() < eps)
        {
            success = true;
            break;
        }
        if (itr_count >= IT_MAX)
        {
            success = false;
            break;
        }
        Eigen::MatrixXd Jall(6, NUM_DOF);
        Jall.setZero();

        _model_rbdl->getFullJacobian(link_end, Jall);
        Eigen::Matrix<double, 6, 6> rot;
        rot.setZero();
        //        cout<<Jall<<endl;
        rot.block(0, 0, 3, 3) = RCur.transpose();
        rot.block(3, 3, 3, 3) = RCur.transpose();
        J.block(3, 0, 3, 6) = Jall.block(0, 6, 3, 6);
        J.block(0, 0, 3, 6) = Jall.block(3, 6, 3, 6);

        Eigen::Matrix<double, 6, 6> Jlog;
        Jlog.setZero();
        pin_Refined::Jlog6(RErr.transpose(), -RErr.transpose() * pErr, Jlog);
        J = -Jlog * J;
        // cout<<J<<endl;
        Eigen::Matrix<double, 6, 6> JJt;
        JJt.noalias() = J * J.transpose();
        JJt.diagonal().array() += damp;
        v.noalias() = -J.transpose() * JJt.ldlt().solve(err);

        q += v * DT;
#if 0
        q[1] = limit_rbdl(q[1], -89.9/57.3, 89.9/57.3);//大臂
        q[2] = limit_rbdl(q[2], 5/57.3,160/57.3);//小臂
        q[3] = limit_rbdl(q[3], -110/57.3,110/57.3);//航向
        q[4] = limit_rbdl(q[4], -89.9/57.3,89.9/57.3);//俯仰
        q[5] = limit_rbdl(q[5], -89.9/57.3,89.9/57.3);//横滚
#endif
    }

    if (success)
    {
        // std::cout << "Convergence achieved!" << std::endl;
        // std::cout<< "itr count= "<<itr_count<<std::endl;
    }
    else
    {
        // std::cout << "\nWarning: the iterative algorithm has not reached convergence to the desired precision" << std::endl;
    }
    // std::cout << "\nresult: " << q.transpose()*57.3 << std::endl;
    // std::cout << "\nfinal error: " << err.transpose() << std::endl;
    q_out[0] = q[0];
    q_out[1] = q[1];
    q_out[2] = q[2];
    q_out[3] = q[3];
    q_out[4] = q[4];
    q_out[5] = q[5];
    return 0;
}

int fk_rbdl(float q_in[6], END_POS *end_pos, END_POS *end_att)
{
    // 导入urdf模型，初始化数据容器
    // RobotModel* _model = new RobotModel();
    struct modelStateData _state = {
        VectorXd::Zero(robot::num_q),
        VectorXd::Zero(robot::num_qdot)};
    double mass;
    Vec3 RPY, linkPos, linkOri, linkVel, linkAngVel;
    MatrixXd cJ, cI, cI_dwl, cenInerJac, Ag_kim, Ag_wensing, AgdotQdot_wensing, H;
    VectorXd L, comvel_2, L_wensing, qdot, G;
    Vec3 compos, comvel, linmomen_dwl;
    rbdl_Vec3 angmomen_dwl, compos_dwl, comvel_dwl;
    Mat3 World2BodyInRbdl, Body2WorldMyself;
    RPY << 0, 0, 0;
    Mat3 R = RotZ_Matrix(RPY[2]) * RotY_Matrix(RPY[1]) * RotX_Matrix(RPY[0]);
    MatrixXd R_6D = MatrixXd::Zero(6, 6);
    R_6D.block(0, 0, 3, 3) = R;
    R_6D.block(3, 3, 3, 3) = R;
    eigenQuaternion qua(R);
    _state._q << 0, 0, 0, qua.x(), qua.y(), qua.z(), // 6 for vitual
        q_in[0], q_in[1], q_in[2],                   // dof num
        q_in[3], q_in[4], q_in[5], q_in[6],
        qua.w();
    // xyz rpy
    _state._qdot << 0, 0, 0, 0, 0, 0, // 6 for vitual
        0, 0, 0., 0.,
        0, 0, 0; // dof num
    _model_rbdl->UpdateSystem(_state._q, _state._qdot);
    int link_end = _model_rbdl->FindLinkId("L7_Link");
    _model_rbdl->getPos(link_end, linkPos);
    end_pos->x = linkPos[0];
    end_pos->y = linkPos[1];
    end_pos->z = linkPos[2];
    // std::cout<<linkPos[0]<<"    "<<linkPos[1]<<"    "<<linkPos[2]<<std::endl;
    _model_rbdl->getOri(link_end, linkOri);

    Eigen::MatrixXd J(6, NUM_DOF);
    J.setZero();
    _model_rbdl->getFullJacobian(link_end, J);
    // std::cout<<J<<std::endl;
    //  使用Eigen将旋转矩阵转换为欧拉角
    Eigen::Vector3d eulerAngle1; // ZYX顺序，yaw,pitch,roll
    eulerAngle1[0] = linkOri[0];
    eulerAngle1[1] = linkOri[1];
    eulerAngle1[2] = linkOri[2];
#if 1
    if (eulerAngle1[0] > EIGEN_PI / 2)
        eulerAngle1[0] = -(EIGEN_PI - eulerAngle1[0]);
    if (eulerAngle1[0] < -EIGEN_PI / 2)
        eulerAngle1[0] = -(EIGEN_PI + eulerAngle1[0]);
    if (eulerAngle1[0] > EIGEN_PI / 2)
        eulerAngle1[0] = -(EIGEN_PI - eulerAngle1[1]);
    if (eulerAngle1[1] < -EIGEN_PI / 2)
        eulerAngle1[1] = -(EIGEN_PI + eulerAngle1[1]);
    if (eulerAngle1[2] > EIGEN_PI / 2)
        eulerAngle1[2] = -(EIGEN_PI - eulerAngle1[2]);
    if (eulerAngle1[2] < -EIGEN_PI / 2)
        eulerAngle1[2] = -(EIGEN_PI + eulerAngle1[2]);
#endif
    end_att->x = eulerAngle1[0];
    end_att->y = eulerAngle1[1];
    end_att->z = eulerAngle1[2];

    return 0;
}

//----------------------------------------------------7dof arm---------------------------------
constexpr double ARM_ANGLE_GAIN = 0.1;  // 零空间增益
constexpr double ARM_ANGLE_DAMP = 1e-2; // 零空间阻尼

static float last_valid_q[2][7] = {0};
template <typename T>
static inline T my_clamp(T val, T lo, T hi)
{
    return (val < lo) ? lo : (val > hi) ? hi
                                        : val;
}

// 计算当前臂形角（经典定义：肩-腕向量与肘部形成的平面角）
static double compute_arm_angle(const Eigen::Vector3d &shoulder,
                                const Eigen::Vector3d &elbow,
                                const Eigen::Vector3d &wrist)
{
    Eigen::Vector3d v_sw = wrist - shoulder;
    Eigen::Vector3d v_se = elbow - shoulder;
    Eigen::Vector3d n = v_sw.cross(v_se); // 平面法向量

    // 定义参考平面法向量（不可与 v_sw 平行）
    Eigen::Vector3d ref = (fabs(v_sw.z()) < 0.9) ? Eigen::Vector3d(0, 0, 1) : Eigen::Vector3d(1, 0, 0);
    // Eigen::Vector3d ref = Eigen::Vector3d(0,1,0);
    //  有符号角度（绕 v_sw 轴）
    double cos_theta = n.dot(ref) / (n.norm() * ref.norm());
    double theta = acos(my_clamp(cos_theta, -1.0, 1.0));

    // 判断方向（右手定则）
    if (n.cross(ref).dot(v_sw) < 0)
        theta = -theta;
    return theta;
}

// 计算臂形角梯度（数值近似）
static VectorXd arm_angle_gradient(RobotModel *model,
                                   const VectorXd &q,
                                   const Vector3_t &shoulder_pos,
                                   const Vector3_t &wrist_pos)
{
    if (!model)
    {
        std::cerr << "[arm_angle_gradient] model is nullptr\n";
        return VectorXd::Zero(NUM_DOF);
    }

    int elbow_link = model->FindLinkId("L4_Link");
    if (elbow_link < 0)
    {
        std::cerr << "[arm_angle_gradient] L4_Link not found\n";
        return VectorXd::Zero(NUM_DOF);
    }

    VectorXd grad = VectorXd::Zero(NUM_DOF);
    const double eps = 1e-2;

    // 检查 q 维度
    if (q.size() != NUM_DOF)
    {
        std::cerr << "[arm_angle_gradient] q.size()!=NUM_DOF\n";
        return grad;
    }

    for (int i = 0; i < NUM_DOF; ++i)
    {
        VectorXd q_plus = q, q_minus = q;
        q_plus[i] += eps;
        q_minus[i] -= eps;

        // 构造完整 q
        VectorXd full_p = VectorXd::Zero(robot::num_q);
        VectorXd full_m = VectorXd::Zero(robot::num_q);
        full_p.segment(6, NUM_DOF) = q_plus;
        full_m.segment(6, NUM_DOF) = q_minus;
        full_p(6 + NUM_DOF) = 1.0; // w
        full_m(6 + NUM_DOF) = 1.0;

        // 先更新模型到 +ε 状态
        modelStateData st_p{full_p, VectorXd::Zero(robot::num_qdot)};
        model->UpdateSystem(st_p._q, st_p._qdot);
        Vec3 elbow_p;
        model->getPos(elbow_link, elbow_p);

        // 再更新模型到 -ε 状态
        modelStateData st_m{full_m, VectorXd::Zero(robot::num_qdot)};
        model->UpdateSystem(st_m._q, st_m._qdot);
        Vec3 elbow_m;
        model->getPos(elbow_link, elbow_m);

        // 检查 NaN/Inf
        for (int k = 0; k < 3; ++k)
        {
            if (!std::isfinite(elbow_p[k]) || !std::isfinite(elbow_m[k]))
            {
                std::cerr << "[arm_angle_gradient] NaN/Inf detected\n";
                return grad;
            }
        }

        Vector3_t e_p(elbow_p[0], elbow_p[1], elbow_p[2]);
        Vector3_t e_m(elbow_m[0], elbow_m[1], elbow_m[2]);
        // std::cout<<"ID="<<i<<" e_p="<<e_p<<" e_m="<<e_m<<" shoulder_pos="<<shoulder_pos<<" wrist_pos="<<wrist_pos<<std::endl;

        double psi_p = compute_arm_angle(shoulder_pos, e_p, wrist_pos);
        double psi_m = compute_arm_angle(shoulder_pos, e_m, wrist_pos);
        grad[i] = (psi_p - psi_m) / (2.0 * eps);
    }
    return grad;
}

int fk_rbdl7(float q_in[7], END_POS *end_pos, END_POS *end_att)
{
    // 导入urdf模型，初始化数据容器
    // RobotModel* _model = new RobotModel();
    struct modelStateData _state = {
        VectorXd::Zero(robot::num_q),
        VectorXd::Zero(robot::num_qdot)};
    double mass;
    Vec3 RPY, linkPos, linkOri, linkVel, linkAngVel;
    MatrixXd cJ, cI, cI_dwl, cenInerJac, Ag_kim, Ag_wensing, AgdotQdot_wensing, H;
    VectorXd L, comvel_2, L_wensing, qdot, G;
    Vec3 compos, comvel, linmomen_dwl;
    rbdl_Vec3 angmomen_dwl, compos_dwl, comvel_dwl;
    Mat3 World2BodyInRbdl, Body2WorldMyself;
    RPY << 0, 0, 0;
    Mat3 R = RotZ_Matrix(RPY[2]) * RotY_Matrix(RPY[1]) * RotX_Matrix(RPY[0]);
    MatrixXd R_6D = MatrixXd::Zero(6, 6);
    R_6D.block(0, 0, 3, 3) = R;
    R_6D.block(3, 3, 3, 3) = R;
    eigenQuaternion qua(R);
    _state._q << 0, 0, 0, qua.x(), qua.y(), qua.z(), // 6 for vitual
        q_in[0], q_in[1], q_in[2],                   // dof num
        q_in[3], q_in[4], q_in[5], q_in[6],
        qua.w();
    // xyz rpy
    _state._qdot << 0, 0, 0, 0, 0, 0, // 6 for vitual
        0, 0, 0., 0.,
        0, 0, 0; // dof num
    _model_rbdl->UpdateSystem(_state._q, _state._qdot);
    int link_end = _model_rbdl->FindLinkId("L7_Link");
    _model_rbdl->getPos(link_end, linkPos);
    end_pos->x = linkPos[0];
    end_pos->y = linkPos[1];
    end_pos->z = linkPos[2];
    _model_rbdl->getOri(link_end, linkOri);

    Eigen::MatrixXd J(6, NUM_DOF);
    J.setZero();
    _model_rbdl->getFullJacobian(link_end, J);
    // std::cout<<J<<std::endl;
    //  使用Eigen将旋转矩阵转换为欧拉角
    Eigen::Vector3d eulerAngle1; // ZYX顺序，yaw,pitch,roll
    eulerAngle1[0] = linkOri[0];
    eulerAngle1[1] = linkOri[1];
    eulerAngle1[2] = linkOri[2];
#if 1
    if (eulerAngle1[0] > EIGEN_PI / 2)
        eulerAngle1[0] = -(EIGEN_PI - eulerAngle1[0]);
    if (eulerAngle1[0] < -EIGEN_PI / 2)
        eulerAngle1[0] = -(EIGEN_PI + eulerAngle1[0]);
    if (eulerAngle1[0] > EIGEN_PI / 2)
        eulerAngle1[0] = -(EIGEN_PI - eulerAngle1[1]);
    if (eulerAngle1[1] < -EIGEN_PI / 2)
        eulerAngle1[1] = -(EIGEN_PI + eulerAngle1[1]);
    if (eulerAngle1[2] > EIGEN_PI / 2)
        eulerAngle1[2] = -(EIGEN_PI - eulerAngle1[2]);
    if (eulerAngle1[2] < -EIGEN_PI / 2)
        eulerAngle1[2] = -(EIGEN_PI + eulerAngle1[2]);
#endif
    end_att->x = eulerAngle1[0];
    end_att->y = eulerAngle1[1];
    end_att->z = eulerAngle1[2];

    return 0;
}



int ik_rbdl7(
    END_POS end_pos,
    END_POS end_att,
    float arm_angle,
    float q_in[2][7],
    float q_out[7],
    char sel)
{
    using Eigen::MatrixXd; using Eigen::VectorXd;
    using Eigen::Vector3d; using Eigen::Matrix3d;

    // ---------- 1) 初始化 ----------
    struct modelStateData _state = {
        VectorXd::Zero(robot::num_q),
        VectorXd::Zero(robot::num_qdot)
    };
    const int nq = robot::num_q;
    _state._q    = VectorXd::Zero(nq);
    _state._qdot = VectorXd::Zero(robot::num_qdot);

    const int arm_row = (sel == 1 || sel == '1') ? 1 : 0;

    eigenQuaternion qua = eigenQuaternion::Identity();
    _state._q.head<3>() << 0, 0, 0;
    _state._q.segment<3>(3) << qua.x(), qua.y(), qua.z();
    _state._q.tail(nq - 6).setZero();
    for (int i = 0; i < NUM_DOF; ++i) _state._q(6 + i) = double(q_in[arm_row][i]);
    if (nq > 6 + NUM_DOF) _state._q[6 + NUM_DOF] = qua.w();

    _model_rbdl->UpdateSystem(_state._q, _state._qdot);

    // LinkId 缓存
    static bool link_inited = false;
    static int sh_id = -1, el_id = -1, wr_id = -1;
    if (!link_inited) {
        sh_id = _model_rbdl->FindLinkId("L2_Link");
        el_id = _model_rbdl->FindLinkId("L4_Link");
        wr_id = _model_rbdl->FindLinkId("L7_Link");
        link_inited = true;
    }

    // 肩/肘/腕
    Vec3 sh_v, el_v, wr_v;
    _model_rbdl->getPos(sh_id, sh_v);
    _model_rbdl->getPos(el_id, el_v);
    _model_rbdl->getPos(wr_id, wr_v);
    Vector3d P_sh(sh_v[0], sh_v[1], sh_v[2]);
    Vector3d P_el0(el_v[0], el_v[1], el_v[2]);
    Vector3d P_wr0(wr_v[0], wr_v[1], wr_v[2]);

    const double l1 = (P_el0 - P_sh).norm();
    const double l2 = (P_wr0 - P_el0).norm();

    // 目标位姿（原始）
    Vector3d Pdes_raw(end_pos.x, end_pos.y, end_pos.z);
    Matrix3d Rdes_raw = eul2Rot(end_att.x, end_att.y, end_att.z);

    // ---------- 2) 输入截断（只做一次） ----------
    auto clampv = [](const Eigen::Vector3d& v, double max_norm) -> Eigen::Vector3d {
        double n = v.norm();
        if (n > max_norm && n > 1e-12) return (v * (max_norm / n)).eval();
        return v;
    };
    auto clamp = [](double x, double lo, double hi){ return std::max(lo, std::min(hi, x)); };
    auto safe_acos = [&](double x){ return std::acos(clamp(x, -1.0, 1.0)); };

    {
        Vec3 wr_now0; _model_rbdl->getPos(wr_id, wr_now0);
        Vector3d Pnow0(wr_now0[0], wr_now0[1], wr_now0[2]);
        Vec3 ori0;    _model_rbdl->getOri(wr_id, ori0);
        Matrix3d Rnow0 = eul2Rot(ori0[0], ori0[1], ori0[2]);

        Eigen::Matrix<double,6,1> err6_0 = pin_Refined::log6(
            Rnow0.transpose()*Rdes_raw,
            Rnow0.transpose()*(Pdes_raw - Pnow0)
        );
        Vector3d epos0 = err6_0.head<3>();
        Vector3d eori0 = err6_0.tail<3>();

        Matrix3d Rdelta = Eigen::AngleAxisd(
            eori0.norm(),
            (eori0.norm()>1e-12? eori0.normalized():Vector3d::UnitX())
        ).toRotationMatrix();
        Matrix3d Rdes_eff = Rnow0 * Rdelta;
        Vector3d Pdes_eff = Pnow0 + Rnow0 * epos0;

        Pdes_raw = Pdes_eff;
        Rdes_raw = Rdes_eff;
    }

    // ---------- 3) 肘几何目标 ----------
    Vector3d sw = Pdes_raw - P_sh; double L = sw.norm();
    double alpha = safe_acos( (l1*l1 + L*L - l2*l2) / std::max(2*l1*L,1e-9) );
    Vector3d elbow_vec = (L>1e-9) ? sw * (l1/L) : Vector3d(l1,0,0);
    Vector3d n(-sw.y(), sw.x(), 0.0);
    double rateX = 5.0 * std::abs(sw.x());
    if (rateX < 1.0) n = rateX * n + (1.0-rateX) * Vector3d(0, -sw.z(), sw.y());
    if (n.norm()<1e-9) n = Vector3d(0,1,0);
    n.normalize();
    elbow_vec = Eigen::AngleAxisd(alpha, n) * elbow_vec;
    if (L>1e-9) elbow_vec = Eigen::AngleAxisd(double(arm_angle), sw.normalized()) * elbow_vec;
    const Vector3d Pelbow_des = P_sh + elbow_vec;

    // ---------- 4) 常量 ----------
    const int IT_MAX    = 21;
    const double DT     = 1.0;      // 步长
    const double DAMP_DQ= 5e-2;     // 仅对 dq 的 Tikhonov
    const double EPS_EXIT = 3e-3;
    const double EPS_TINY = 1e-6;

    // 关节位置硬上下界（rad）
    const double QMIN_[7] = {-145.0/57.3, -0.0/57.3, -60.0/57.3, 10.0/57.3, -120.0/57.3, -80.0/57.3, -80.0/57.3};
    const double QMAX_[7] = {145.0/57.3,  80.0/57.3,  30.0/57.3,   140.0/57.3,       120.0/57.3,  80.0/57.3,  80.0/57.3};


    // ---------- 5) QP 工具与缓存 ----------
    const int NV = 7;

    // C++11 版本：类型明确的填充函数（不使用泛型 lambda）
    auto fillRowMajor_7x7 = [](const Eigen::Matrix<double,7,7>& M, std::vector<qpOASES::real_t>& out){
        for(int i=0;i<7;i++) for(int j=0;j<7;j++) out[i*7 + j] = qpOASES::real_t(M(i,j));
    };
    auto fillRowMajor_6x7 = [](const Eigen::Matrix<double,6,7>& M, std::vector<qpOASES::real_t>& out){
        for(int i=0;i<6;i++) for(int j=0;j<7;j++) out[i*7 + j] = qpOASES::real_t(M(i,j));
    };
    auto fillArray_7 = [](const Eigen::Matrix<double,7,1>& V, std::vector<qpOASES::real_t>& out){
        for(int i=0;i<7;i++) out[i] = qpOASES::real_t(V(i));
    };
    auto fillArray_6 = [](const Eigen::Matrix<double,6,1>& V, std::vector<qpOASES::real_t>& out){
        for(int i=0;i<6;i++) out[i] = qpOASES::real_t(V(i));
    };

    // 行主序缓冲（一次分配，循环内只写值）
    std::vector<qpOASES::real_t> Hq1(7*7), gq1(7), lbq1(7), ubq1(7);
    std::vector<qpOASES::real_t> Hq2(7*7), gq2(7), Aeq_q(6*7), lbq2(7), ubq2(7), lbA2(6), ubA2(6);

    // 每只手臂独立缓存一套求解器（安全热启动）
    static qpOASES::SQProblem solver1_cache[2] = {
        qpOASES::SQProblem(NV, /*M=*/0),
        qpOASES::SQProblem(NV, /*M=*/0)
    };
    static qpOASES::SQProblem solver2_cache[2] = {
        qpOASES::SQProblem(NV, /*Meq=*/6),
        qpOASES::SQProblem(NV, /*Meq=*/6)
    };
    static bool qp1_inited_cache[2] = {false,false};
    static bool qp2_inited_cache[2] = {false,false};
    static bool opts_set[2] = {false,false};

    qpOASES::SQProblem& solver1 = solver1_cache[arm_row];
    qpOASES::SQProblem& solver2 = solver2_cache[arm_row];
    bool& qp1_inited = qp1_inited_cache[arm_row];
    bool& qp2_inited = qp2_inited_cache[arm_row];

    if (!opts_set[arm_row]) {
        qpOASES::Options opts; opts.setToMPC(); opts.printLevel = qpOASES::PL_NONE;
        solver1.setOptions(opts);
        solver2.setOptions(opts);
        opts_set[arm_row] = true;
    }

    // ---------- 6) 迭代 ----------
    VectorXd q = _state._q;

    auto smoothstep = [](double edge0, double edge1, double x){
        double t = 0.0;
        if (edge1 != edge0) t = (x - edge0) / (edge1 - edge0);
        t = std::max(0.0, std::min(1.0, t));
        return t*t*(3.0 - 2.0*t);
    };

    // 注意：getFullJacobian 需要 MatrixXd&，这里用动态矩阵并提前 resize
    MatrixXd Jall;    Jall.resize(6, NUM_DOF + 6);
    MatrixXd Jall_el; Jall_el.resize(6, NUM_DOF + 6);

    for (int itr = 0; itr < IT_MAX; ++itr) {
        double W_EL = (itr < 7 ? 0.08 : (itr < 14 ? 0.01 : 0.0));
        double sWe  = std::sqrt(W_EL);

        _state._q = q; _state._qdot.setZero();
        _model_rbdl->UpdateSystem(_state._q, _state._qdot);

        // 末端状态
        Vec3 wr_now; _model_rbdl->getPos(wr_id, wr_now);
        Vector3d Pnow(wr_now[0], wr_now[1], wr_now[2]);
        Vec3 ori;    _model_rbdl->getOri(wr_id, ori);
        Matrix3d Rnow = eul2Rot(ori[0], ori[1], ori[2]);

        // EE 6D误差
        Eigen::Matrix<double,6,1> err6 = pin_Refined::log6(
            Rnow.transpose()*Rdes_raw,
            Rnow.transpose()*(Pdes_raw - Pnow)
        );
        Vector3d e_pos = err6.head<3>();
        Vector3d e_ori = err6.tail<3>();

        // 末端雅可比（转到 body）
        _model_rbdl->getFullJacobian(wr_id, Jall);
        Eigen::Matrix<double,6,7> Jw; Jw.setZero();
        Jw.block<3,7>(0,0) = Jall.block<3,7>(3,6);
        Jw.block<3,7>(3,0) = Jall.block<3,7>(0,6);

        Eigen::Matrix<double,6,6> Jlog; Jlog.setZero();
        pin_Refined::Jlog6(
            (Rnow.transpose()*Rdes_raw).transpose(),
            -(Rnow.transpose()*Rdes_raw).transpose() * (Rnow.transpose()*(Pdes_raw-Pnow)),
            Jlog
        );
        Eigen::Matrix<double,6,7> Jee = (-Jlog) * Jw;

        // u_sw_body 已经单位化
        const double THRESH = 20.0 * M_PI / 180.0;
        const double BAND   = 5.0  * M_PI / 180.0;
        double q4   = q(6 + 3);
        double slen = smoothstep(THRESH + BAND, THRESH - BAND, q4); // 关节角“伸直程度”的权重(0..1)
        Vector3d sw_cur_W = Pnow - P_sh;
        Vector3d u_sw_W = (sw_cur_W.norm() > 1e-9) ? sw_cur_W.normalized() : Vector3d::UnitX();
        Vector3d u_sw_body = Rnow.transpose() * u_sw_W;

        if (u_sw_body.norm() > 1e-9) {
            u_sw_body.normalize();
            // 只对“向外伸”的速度/误差做截断：alpha>0
            double alpha = u_sw_body.dot(e_pos);     // e_pos 在 u 方向上的分量
            double alpha_pos = std::max(0.0, alpha); // 仅保留正向（从肩到腕）
            double s_eff = slen;                      // 也可再乘个速度铰链 h(α) 做更平滑

            // 位置误差：减去正向分量
            e_pos = e_pos - (s_eff * alpha_pos) * u_sw_body;

            // 雅可比：只减掉会“制造正向分量”的那一部分
            // 等价于对块做 (I - s_eff * u u^T) 的“半空间版本”
            auto Jpos = Jee.block<3,7>(0,0);
            Jpos = Jpos - s_eff * u_sw_body * (u_sw_body.transpose() * Jpos); // 只影响产生正向分量的方向
            Jee.block<3,7>(0,0) = Jpos;
        }


        Eigen::Matrix<double,6,1> err6_mod;
        err6_mod << e_pos, e_ori;

        // 肘误差（body）与随动雅可比
        Eigen::Matrix<double,3,1> el_now; _model_rbdl->getPos(el_id, el_now);
        Vector3d Pel(el_now[0], el_now[1], el_now[2]);
        Vector3d e_el_body = Rnow.transpose() * (Pelbow_des - Pel);

        _model_rbdl->getFullJacobian(el_id, Jall_el);
        Eigen::Matrix<double,3,7> Jv_el_W = Jall_el.block<3,7>(3,6);
        Eigen::Matrix<double,3,7> Jomega_ee_body = Rnow.transpose() * Jw.block<3,7>(3,0);
        auto skew = [](const Vector3d& a){
            Matrix3d A;
            A <<     0, -a.z(),  a.y(),
                  a.z(),     0, -a.x(),
                 -a.y(),  a.x(),     0;
            return A;
        };
        Eigen::Matrix<double,3,7> Jel = skew(e_el_body)*Jomega_ee_body - Rnow.transpose()*Jv_el_W;

        // 退出判据
        double exit_metric = err6_mod.norm() + sWe * e_el_body.norm();
        if (exit_metric < EPS_EXIT ||
            (e_pos.norm()+e_ori.norm() < EPS_TINY && e_el_body.norm() < EPS_TINY)) {
            break;
        }

        // ---------- 层 1：EE 高优先级 QP ----------
        Eigen::Matrix<double,7,7> H1 = Jee.transpose() * Jee;
        for (int d=0; d<7; ++d) H1(d,d) += DAMP_DQ;
        Eigen::Matrix<double,7,1> g1 = Jee.transpose() * (DT * err6_mod);

        Eigen::Matrix<double,7,1> lbz, ubz;
        for (int j=0;j<7;j++){
            lbz(j) = QMIN_[j] - q(6+j);
            ubz(j) = QMAX_[j] - q(6+j);
        }

        // 填充行主序缓冲
        fillRowMajor_7x7(H1, Hq1);
        fillArray_7(g1, gq1);
        fillArray_7(lbz, lbq1);
        fillArray_7(ubz, ubq1);

        qpOASES::int_t nWSR1 = 60;
        qpOASES::returnValue ret1;
        if (!qp1_inited){
            ret1 = solver1.init(Hq1.data(), gq1.data(), /*A*/nullptr,
                                lbq1.data(), ubq1.data(), /*lbA*/nullptr, /*ubA*/nullptr, nWSR1);
            qp1_inited = (ret1 == qpOASES::SUCCESSFUL_RETURN);
        } else {
            ret1 = solver1.hotstart(Hq1.data(), gq1.data(), /*A*/nullptr,
                                    lbq1.data(), ubq1.data(), /*lbA*/nullptr, /*ubA*/nullptr, nWSR1);
            if (ret1 != qpOASES::SUCCESSFUL_RETURN){
                solver1.reset(); nWSR1 = 200;
                ret1 = solver1.init(Hq1.data(), gq1.data(), nullptr,
                                    lbq1.data(), ubq1.data(), nullptr, nullptr, nWSR1);
                qp1_inited = (ret1 == qpOASES::SUCCESSFUL_RETURN);
            }
        }

        Eigen::Matrix<double,7,1> dq1 = Eigen::Matrix<double,7,1>::Zero();
        if (ret1 == qpOASES::SUCCESSFUL_RETURN){
            qpOASES::real_t z1_buf[7];
            solver1.getPrimalSolution(z1_buf);
            for (int i=0;i<7;i++) dq1(i) = double(z1_buf[i]);
        } else {
            // 回退：DLS（仅EE）
            Eigen::Matrix<double,6,6> JJt = (Jee * Jee.transpose());
            for (int k=0;k<6;k++) JJt(k,k) += 1e-4;
            dq1 = - Jee.transpose() * JJt.ldlt().solve(err6_mod) * DT;
        }

        // 锁定第1层任务输出：beq = Jee * dq1
        Eigen::Matrix<double,6,1> beq = Jee * dq1;

        // ---------- 层 2：肘 次优先级 QP（带等式锁定） ----------
        Eigen::Matrix<double,3,7> J2 = sWe * Jel;
        Eigen::Matrix<double,3,1> e2 = sWe * e_el_body;

        Eigen::Matrix<double,7,7> H2 = J2.transpose()*J2;
        for (int d=0; d<7; ++d) H2(d,d) += DAMP_DQ;
        Eigen::Matrix<double,7,1> g2 = J2.transpose()*(DT*e2);

        fillRowMajor_7x7(H2, Hq2);
        fillArray_7(g2, gq2);
        fillRowMajor_6x7(Jee, Aeq_q);
        fillArray_7(lbz, lbq2);
        fillArray_7(ubz, ubq2);
        fillArray_6(beq, lbA2);
        fillArray_6(beq, ubA2);

        qpOASES::int_t nWSR2 = 120;
        qpOASES::returnValue ret2;
        if (!qp2_inited){
            ret2 = solver2.init(Hq2.data(), gq2.data(), Aeq_q.data(),
                                lbq2.data(), ubq2.data(), lbA2.data(), ubA2.data(), nWSR2);
            qp2_inited = (ret2 == qpOASES::SUCCESSFUL_RETURN);
        } else {
            ret2 = solver2.hotstart(Hq2.data(), gq2.data(), Aeq_q.data(),
                                    lbq2.data(), ubq2.data(), lbA2.data(), ubA2.data(), nWSR2);
            if (ret2 != qpOASES::SUCCESSFUL_RETURN){
                solver2.reset(); nWSR2 = 200;
                ret2 = solver2.init(Hq2.data(), gq2.data(), Aeq_q.data(),
                                    lbq2.data(), ubq2.data(), lbA2.data(), ubA2.data(), nWSR2);
                qp2_inited = (ret2 == qpOASES::SUCCESSFUL_RETURN);
            }
        }

        // 取解 & 更新 q
        Eigen::Matrix<double,7,1> dq_apply = dq1;
        if (ret2 == qpOASES::SUCCESSFUL_RETURN){
            qpOASES::real_t z2_buf[7];
            solver2.getPrimalSolution(z2_buf);
            for (int i=0;i<7;i++) dq_apply(i) = double(z2_buf[i]);  // 满足等式后的修正
        }
        for (int i=0;i<7;i++) q(6+i) += dq_apply(i);
    }

    // ---------- 7) 输出 ----------
    for (int i=0;i<NUM_DOF;i++) q_out[i] = static_cast<float>(q(6+i));
    return 0;
}

int rbdl_inverse_dynamics(
    float q_in[7],
    float qd_in[7],
    float qdd_in[7],
    float tau_out[7])
{
    VectorNd Q = VectorNd::Zero(robot::num_q); // 完整状态，含浮动基座
    VectorNd QDot = VectorNd::Zero(robot::num_qdot);
    VectorNd QDDot = VectorNd::Zero(robot::num_qdot);
    VectorNd Tau = VectorNd::Zero(robot::num_qdot);

    // 复制七个关节的输入（假设从第6个 DOF 开始）
    for (int i = 0; i < NUM_DOF; i++)
    {
        Q[6 + i] = q_in[i];
        QDot[6 + i] = qd_in[i];
        QDDot[6 + i] = qdd_in[i];
    }
    // 四元数 w 分量
    Q[6 + NUM_DOF] = 1.0;

    // 调用 RBDL 原生函数
    InverseDynamics(*_model_rbdl->getModel(), Q, QDot, QDDot, Tau);

    // 截取 7 个关节的输出
    for (int i = 0; i < NUM_DOF; i++)
    {
        tau_out[i] = static_cast<float>(Tau[6 + i]);
    }

    return 0;
}

int rbdl_inverse_dynamics_matrix(
    float q_in[7],
    float qd_in[7],
    float qdd_in[7],
    float tau_out[7])
{
    // using namespace RigidBodyDynamics;
    // using namespace RigidBodyDynamics::Math;

    // --- Step 1: 构造广义坐标向量 ---
    VectorNd Q = VectorNd::Zero(robot::num_q);
    VectorNd QDot = VectorNd::Zero(robot::num_qdot);
    VectorNd QDDot = VectorNd::Zero(robot::num_qdot);

    for (int i = 0; i < NUM_DOF; i++)
    {
        Q[6 + i] = q_in[i];
        QDot[6 + i] = qd_in[i];
        QDDot[6 + i] = qdd_in[i];
    }
    // 基座四元数 w 分量
    Q[6 + NUM_DOF] = 1.0;

    // --- Step 2: M(q) ---
    MatrixNd H = MatrixNd::Zero(robot::num_qdot, robot::num_qdot);
    CompositeRigidBodyAlgorithm(*_model_rbdl->getModel(), Q, H, true);

    // --- Step 3: N(q,qd) = C(q,qd)*qd + g(q) ---
    VectorNd N = VectorNd::Zero(robot::num_qdot);
    NonlinearEffects(*_model_rbdl->getModel(), Q, QDot, N);

    // --- Step 4: 力矩 tau = M*Qdd + N ---
    VectorNd Tau = H * QDDot + N;

    // --- Step 5: 拷贝 7个关节输出 ---
    for (int i = 0; i < NUM_DOF; i++)
    {
        tau_out[i] = static_cast<float>(Tau[6 + i]);
    }

    return 0;
}
#if 1
static float tau_max[7] = {5, 5, 5,     2, 2, 2, 2}; // 例子，可根据机械臂规格设置
static float tau_min[7] = {-5, -5, -5, -2, -2, -2, -2};
#else
static float tau_max[7] = {30, 24, 24, 24, 8, 8, 8}; // 例子，可根据机械臂规格设置
static float tau_min[7] = {-30, -24, -24, -24, -8, -8, -8};
#endif
int rbdl_joint_impedance_standard(
    const float q_in[7],       // 实际关节角度
    const float qd_in[7],      // 实际关节速度
    const float qdd_in[7],     // 实际关节加速度 (外部差分估计得到)
    const float q_des_in[7],   // 期望关节角度
    const float qd_des_in[7],  // 期望关节速度
    const float qdd_des_in[7], // 期望关节加速度
    const float Kdiag[7],      // 刚度参数
    const float Ddiag[7],      // 阻尼参数
    float tau_out[7]           // 输出力矩
)
{

    // --- Step1: 转成 double ---
    Eigen::VectorXd q = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(q_in).cast<double>();
    Eigen::VectorXd qd = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(qd_in).cast<double>();
    Eigen::VectorXd qdd = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(qdd_in).cast<double>(); // 这里没用
    Eigen::VectorXd q_des = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(q_des_in).cast<double>();
    Eigen::VectorXd qd_des = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(qd_des_in).cast<double>();
    Eigen::VectorXd qdd_des = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(qdd_des_in).cast<double>();
    Eigen::VectorXd K = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(Kdiag).cast<double>();
    Eigen::VectorXd D = Eigen::Map<const Eigen::Matrix<float, 7, 1>>(Ddiag).cast<double>();

    // --- Step2: RBDL 广义坐标 ---
    VectorNd Q = VectorNd::Zero(robot::num_q);
    VectorNd QDot = VectorNd::Zero(robot::num_qdot);
    for (int i = 0; i < 7; i++)
    {
        Q[6 + i] = q[i];
        QDot[6 + i] = qd[i];
    }
    Q[6 + 7] = 1.0;

    // --- Step3: 计算 H 和 N ---
    MatrixNd Hfull = MatrixNd::Zero(robot::num_qdot, robot::num_qdot);
    CompositeRigidBodyAlgorithm(*_model_rbdl->getModel(), Q, Hfull, true);

    VectorNd Nfull = VectorNd::Zero(robot::num_qdot);
    NonlinearEffects(*_model_rbdl->getModel(), Q, QDot, Nfull);

    Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>
        H_e(Hfull.data(), Hfull.rows(), Hfull.cols());
    Eigen::Matrix<double, 7, 7> H = H_e.block<7, 7>(6, 6);

    Eigen::Map<const Eigen::VectorXd> N_e(Nfull.data(), Nfull.size());
    Eigen::VectorXd N = N_e.segment(6, 7);

    // --- Step4: 误差 ---
    Eigen::VectorXd e = q_des - q;
    Eigen::VectorXd ed = qd_des - qd;

    // --- Step5: 阻抗律 (eq5) ---
    Eigen::VectorXd tau = H * qdd_des + D.asDiagonal() * ed + K.asDiagonal() * e + N;

    // --- Step6: 转回 float ---
    for (int i = 0; i < 7; i++)
    {
        float t = static_cast<float>(tau[i]);
        if (t > tau_max[i])
            t = tau_max[i];
        if (t < tau_min[i])
            t = tau_min[i];
        tau_out[i] = t;
    }
    return 0;
}

void impedance_solver_pos(const END_POS &X_r, const END_POS &dX_r,
                          const END_POS &X, const END_POS &dX,
                          END_POS &X_d,
                          float K_d, float B_d, float F_max, float alpha)
{
    // --- Step 1: 误差 ---
    float e_pos[3] = {X_r.x - X.x,
                      X_r.y - X.y,
                      X_r.z - X.z};

    float e_vel[3] = {dX_r.x - dX.x,
                      dX_r.y - dX.y,
                      dX_r.z - dX.z};

    float dX_corr[3];

    for (int i = 0; i < 3; i++)
    {
        // --- Step 2: 虚拟力 ---
        float F_tmp = K_d * e_pos[i] + B_d * e_vel[i];

        if (fabs(F_tmp) <= F_max)
        {
            // 阈值以内：正常阻抗
            dX_corr[i] = alpha * F_tmp;
        }
        else
        {
            // 阈值以外：完全让步（力不再增加）
            dX_corr[i] = alpha * (F_tmp > 0 ? F_max : -F_max);
        }
    }

    printf("dX_corr:    %lf,    %lf,    %lf  \n", e_pos[2], e_pos[1], e_pos[2]);
    // --- Step 3: 柔顺后的目标 ---
    X_d.x = X.x + dX_corr[0];
    X_d.y = X.y + dX_corr[1];
    X_d.z = X.z + dX_corr[2];
}

int rbdl_end_effector_compensator_with_elbow_impedance_p(
    const float q[7],
    const float qd[7],
    END_POS Pdes_in,     // 若结构体成员是 double，建议改成 float 成员
    END_POS Rdes_eulZYX, // 同上
    const float Kp6[6],
    const float Kd6[6],
    float arm_angle,
    float dt,
    float tau_out[7])
{
    // ===== Float 类型别名 =====
    using Mat6x7f = Eigen::Matrix<float, 6, 7>;
    using Mat3x7f = Eigen::Matrix<float, 3, 7>;
    using Mat7x7f = Eigen::Matrix<float, 7, 7>;
    using Vec6f = Eigen::Matrix<float, 6, 1>;
    using Vec3f = Eigen::Matrix<float, 3, 1>;
    using Vec7f = Eigen::Matrix<float, 7, 1>;

    // ===== 可调参数（float）=====
    constexpr float TAU_ORI = 0.04f;       // 姿态低通时间常数
    constexpr float MAX_POS_DELTA = 0.04f; // 末端每周期最大位置步进

    constexpr float TAU_ARM = 0.02f;     // 臂型角一阶低通
    constexpr float MAX_ARM_RATE = 2.0f; // 臂型角最大变化速率 (rad/s)

    constexpr float K_EL_P = 20.0f; // 肘部副任务 PD
    constexpr float K_EL_D = 0.2f;
    constexpr float PEL_LP_ALPHA = 0.18f;    // 肘几何目标 LPF 系数
    constexpr float TAU_EL_LP_ALPHA = 0.22f; // 肘力矩 LPF 系数

    constexpr int J4_IDX = 3;
    constexpr float J4_THRESH_RAD = -44.0f * float(M_PI) / 180.0f;
    constexpr float RCEN_ERR = 0.08f; // 向心“虚拟位移”长度
    constexpr float EPS = 1e-9f;

    auto clampf = [](float x, float lo, float hi)
    { return std::max(lo, std::min(hi, x)); };

    // ===== 1) 更新 RBDL 模型（仍用 double）=====
    RigidBodyDynamics::Math::VectorNd Q = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_q);
    RigidBodyDynamics::Math::VectorNd QDot = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_qdot);
    for (int i = 0; i < 7; i++)
    {
        Q[6 + i] = static_cast<double>(q[i]);
        QDot[6 + i] = static_cast<double>(qd[i]);
    }
    if (6 + NUM_DOF < (int)Q.size())
        Q[6 + NUM_DOF] = 1.0;
    _model_rbdl->UpdateSystem(Q, QDot);

    // Link 索引
    const int ee = _model_rbdl->FindLinkId("L7_Link");
    const int sh_cen = _model_rbdl->FindLinkId("L2_Link");  // 向心参考肩
    const int el_task = _model_rbdl->FindLinkId("L4_Link"); // 肘（雅可比）

    // 肘几何链：肩=L2，肘=L4，腕=L6(或 L7，如你模型所示我继续用 L7)
    const int sh_geo = _model_rbdl->FindLinkId("L2_Link");
    const int el_geo = _model_rbdl->FindLinkId("L4_Link");
    const int wr_geo = _model_rbdl->FindLinkId("L7_Link");
    if (ee < 0 || sh_cen < 0 || el_task < 0 || sh_geo < 0 || el_geo < 0 || wr_geo < 0)
        return -1;

    // 当前末端位姿（double -> float）
    Eigen::Matrix<double, 3, 1> pos_ee_v_d, ori_ee_v_d;
    _model_rbdl->getPos(ee, pos_ee_v_d);
    _model_rbdl->getOri(ee, ori_ee_v_d);
    Vec3f Pnow = pos_ee_v_d.cast<float>();
    // 若你的 eul2Rot 只有 double 版本：先用 double 算，再 cast 到 float
    Eigen::Matrix3d Rnow_d = eul2Rot(ori_ee_v_d[0], ori_ee_v_d[1], ori_ee_v_d[2]);
    Eigen::Matrix3f Rnow = Rnow_d.cast<float>();

    // 向心参考肩位置（L2）
    Eigen::Matrix<double, 3, 1> sh_cen_v_d;
    _model_rbdl->getPos(sh_cen, sh_cen_v_d);
    Vec3f P_sh_cen = sh_cen_v_d.cast<float>();

    // ===== 1.2) 末端位置目标截断（float）=====
    Vec3f Pdes_raw(Pdes_in.x, Pdes_in.y, Pdes_in.z);
    Vec3f delta = Pdes_raw - Pnow;
    float dnorm = delta.norm();
    Vec3f Pdes = (dnorm > MAX_POS_DELTA && dnorm > 1e-12f)
                     ? (Pnow + (delta / dnorm) * MAX_POS_DELTA)
                     : Pdes_raw;

    // ===== 1.3) 臂型角滤波（float）=====
    static float arm_angle_lp = 0.0f;
    static bool arm_angle_init = false;
    if (!arm_angle_init)
    {
        arm_angle_lp = arm_angle;
        arm_angle_init = true;
    }
    float alpha_arm = (dt > 0.0f) ? clampf(1.0f - std::exp(-dt / TAU_ARM), 0.0f, 1.0f) : 1.0f;
    float arm_angle_lpf = alpha_arm * arm_angle + (1.0f - alpha_arm) * arm_angle_lp;
    float max_step = MAX_ARM_RATE * std::max(1e-8f, dt);
    float diff = arm_angle_lpf - arm_angle_lp;
    diff = clampf(diff, -max_step, max_step);
    arm_angle_lp += diff;
    if (std::fabs(arm_angle - arm_angle_lp) < 1e-4f)
        arm_angle_lp = arm_angle;

    // ===== 1.5) 姿态 slerp 低通（若只有 double 版本，则桥接）=====
    // 目标姿态欧拉角
    Eigen::Vector3d eul_des_d(double(Rdes_eulZYX.x), double(Rdes_eulZYX.y), double(Rdes_eulZYX.z));
    Eigen::Quaterniond q_des_target_d = quatFromEulZYX(eul_des_d[0], eul_des_d[1], eul_des_d[2]);

    static Eigen::Quaternionf qdes_lp = Eigen::Quaternionf::Identity();
    Eigen::Quaternionf qnow_f(Rnow);
    if (qdes_lp.coeffs().squaredNorm() < 1e-12f)
        qdes_lp = qnow_f;

    // 同半球处理（若只有 double 版本）
    Eigen::Quaterniond qdes_lp_d = Eigen::Quaterniond(qdes_lp.w(), qdes_lp.x(), qdes_lp.y(), qdes_lp.z());
    makeSameHemisphere(qdes_lp_d, q_des_target_d);
    qdes_lp = Eigen::Quaternionf(float(qdes_lp_d.w()), float(qdes_lp_d.x()), float(qdes_lp_d.y()), float(qdes_lp_d.z()));

    float alpha_ori = (dt > 0.0f) ? clampf(1.0f - std::exp(-dt / TAU_ORI), 0.0f, 1.0f) : 1.0f;
    // slerp 用 float
    Eigen::Quaternionf q_des_target_f = q_des_target_d.cast<float>();
    qdes_lp = qdes_lp.slerp(alpha_ori, q_des_target_f).normalized();
    Eigen::Matrix3f Rdes = qdes_lp.toRotationMatrix();

    // ===== 2) 末端 6D 阻抗 PD（err / vel 用 float；log6 若只有 double 则桥接）=====
    Eigen::Matrix3f RErr_f = Rnow.transpose() * Rdes;
    Vec3f pErr_f = Rnow.transpose() * (Pdes - Pnow);

    // log6 计算：若只有 double 版本，先转 double 调用，再 cast 回来
    Eigen::Matrix<double, 3, 3> RErr_d = RErr_f.cast<double>();
    Eigen::Matrix<double, 3, 1> pErr_d = pErr_f.cast<double>();
    Eigen::Matrix<double, 6, 1> err6_d = pin_Refined::log6(RErr_d, pErr_d);
    Vec6f err6 = err6_d.cast<float>();

    Vec6f Kp, Kd;
    for (int i = 0; i < 6; i++)
    {
        Kp(i) = Kp6[i];
        Kd(i) = Kd6[i];
    }

    // Jacobian：RBDL 输出 double -> float
    Eigen::MatrixXd Jall_tmp_d(6, 6 + NUM_DOF);
    Jall_tmp_d.setZero();
    _model_rbdl->getFullJacobian(ee, Jall_tmp_d);

    Mat6x7f Jw;
    Jw.setZero();
    // 世界系：上半（角速度）/下半（线速度）转换到我们使用的顺序
    Jw.block<3, 7>(0, 0) = Jall_tmp_d.block<3, 7>(3, 6).cast<float>(); // 线速度
    Jw.block<3, 7>(3, 0) = Jall_tmp_d.block<3, 7>(0, 6).cast<float>(); // 角速度

    Vec7f qd_f;
    for (int i = 0; i < 7; i++)
        qd_f(i) = qd[i];
    Vec6f xdot = Jw * qd_f;

    // 原始 PD 加速度（float）
    Vec6f xdd_task = Kp.cwiseProduct(err6) + Kd.cwiseProduct(-xdot);

    // ===== 向心 PD 叠加（q4 > 阈值）=====
    if (q[J4_IDX] > J4_THRESH_RAD)
    {
        Vec3f rhat_W = (P_sh_cen - Pnow);
        float rnorm = rhat_W.norm();
        if (rnorm > EPS)
        {
            rhat_W /= rnorm;
            Vec3f rhat_B = Rnow.transpose() * rhat_W;

            Vec3f e_cen_B = RCEN_ERR * rhat_B;
            Vec3f v_lin_B = xdot.head<3>();
            float v_rad = v_lin_B.dot(rhat_B);
            Vec3f v_rad_B = v_rad * rhat_B;

            Vec3f Kp_lin(Kp6[0], Kp6[1], Kp6[2]);
            Vec3f Kd_lin(Kd6[0], Kd6[1], Kd6[2]);
            Vec3f a_cen_B = Kp_lin.cwiseProduct(e_cen_B) + Kd_lin.cwiseProduct(-v_rad_B);
            xdd_task.head<3>() += a_cen_B;
        }
    }

    // ===== 3) H, Nq from RBDL（double），并桥接到 float =====
    using MatrixNd = RigidBodyDynamics::Math::MatrixNd;
    using VectorNd = RigidBodyDynamics::Math::VectorNd;

    MatrixNd Hfull = MatrixNd::Zero(robot::num_qdot, robot::num_qdot);
    CompositeRigidBodyAlgorithm(*_model_rbdl->getModel(), Q, Hfull, true);
    VectorNd Nfull = VectorNd::Zero(robot::num_qdot);
    NonlinearEffects(*_model_rbdl->getModel(), Q, QDot, Nfull);

    Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> H_e(Hfull.data(), Hfull.rows(), Hfull.cols());
    Eigen::Matrix<double, 7, 7> H_d = 0.5 * (H_e.block<7, 7>(6, 6) + H_e.block<7, 7>(6, 6).transpose());

    Eigen::Map<const Eigen::VectorXd> N_e(Nfull.data(), Nfull.size());
    Eigen::Matrix<double, 7, 1> Nq_d = N_e.segment(6, 7);

    // ===== 4) 操作空间惯量映射（double），输入/输出在边界 cast =====
    const double eps_reg_H = 1e-8;
    Eigen::Matrix<double, 7, 7> H_reg = H_d;
    H_reg.diagonal().array() += eps_reg_H;
    Eigen::LDLT<Eigen::Matrix<double, 7, 7>> ldltH(H_reg);
    if (ldltH.info() != Eigen::Success)
    {
        H_reg.diagonal().array() += 1e-6;
        ldltH.compute(H_reg);
        if (ldltH.info() != Eigen::Success)
            return -3;
    }
    Eigen::Matrix<double, 7, 7> H_inv_d = ldltH.solve(Eigen::Matrix<double, 7, 7>::Identity());

    Eigen::Matrix<double, 6, 7> Jw_d = Jw.cast<double>();
    Eigen::Matrix<double, 6, 6> JJt = Jw_d * H_inv_d * Jw_d.transpose();
    JJt.diagonal().array() += 1e-6;
    Eigen::Matrix<double, 6, 6> Lambda_d = JJt.inverse();

    // tau_task = J^T * Lambda * xdd_task
    Eigen::Matrix<double, 6, 1> xdd_task_d = xdd_task.cast<double>();
    Eigen::Matrix<double, 7, 1> tau_task_d = Jw_d.transpose() * (Lambda_d * xdd_task_d);

    // ===== 5) 肘几何目标 + LPF（L2/L4/L6，用 float 计算几何）=====
    Eigen::Matrix<double, 3, 1> sh_geo_v_d, el_geo_v_d, wr_geo_v_d;
    _model_rbdl->getPos(sh_geo, sh_geo_v_d);
    _model_rbdl->getPos(el_geo, el_geo_v_d);
    _model_rbdl->getPos(wr_geo, wr_geo_v_d);
    Vec3f P_sh_geo = sh_geo_v_d.cast<float>();
    Vec3f P_el0_geo = el_geo_v_d.cast<float>();
    Vec3f P_wr0_geo = wr_geo_v_d.cast<float>();

    Vec3f sw = Pdes - P_sh_geo;
    float L = sw.norm();
    bool elbow_enabled = true;
    Vec3f Pelbow_des = P_el0_geo;
    {
        float l1 = (P_el0_geo - P_sh_geo).norm();  // L2->L4
        float l2 = (P_wr0_geo - P_el0_geo).norm(); // L4->L6/7
        if (L <= (l1 + l2 - 1e-6f) && L > 1e-9f)
        {
            float cosang = (l1 * l1 + L * L - l2 * l2) / std::max(2.0f * l1 * L, 1e-9f);
            cosang = std::max(-1.0f, std::min(1.0f, cosang));
            float alpha_ang = std::acos(cosang);

            Vec3f elbow_vec;
            if (L > 1e-9f)
            {
                elbow_vec = sw * (l1 / L);
            }
            else
            {
                elbow_vec.setZero();
            }
            Vec3f n(-sw.y(), sw.x(), 0.0f);
            float rateX = 5.0f * std::fabs(sw.x());
            if (rateX < 1.0f)
                n = rateX * n + (1.0f - rateX) * Vec3f(0.0f, -sw.z(), sw.y());
            if (n.squaredNorm() < 1e-9f)
                n = Vec3f(0.0f, 1.0f, 0.0f);
            n.normalize();

            // Eigen::AngleAxis 支持 float
            elbow_vec = Eigen::AngleAxisf(alpha_ang, n) * elbow_vec;
            Vec3f sw_hat = (L > 1e-9f) ? (sw / L) : Vec3f(1, 0, 0);
            elbow_vec = Eigen::AngleAxisf(arm_angle_lp, sw_hat) * elbow_vec;
            Pelbow_des = P_sh_geo + elbow_vec;
        }
        else
        {
            elbow_enabled = false;
            Pelbow_des = P_el0_geo;
        }
    }
    static Vec3f Pelbow_des_lp = Pelbow_des;
    if (Pelbow_des_lp.squaredNorm() < 1e-12f)
        Pelbow_des_lp = Pelbow_des;
    Pelbow_des_lp = PEL_LP_ALPHA * Pelbow_des + (1.0f - PEL_LP_ALPHA) * Pelbow_des_lp;
    Pelbow_des = Pelbow_des_lp;

    // ===== 6) 肘任务：操作空间阻抗（零空间投影）=====
    // N_dyn = I - H^{-1} J^T (J H^{-1} J^T)^{-1} J
    Eigen::Matrix<double, 6, 6> tmp6N = Jw_d * H_inv_d * Jw_d.transpose();
    tmp6N.diagonal().array() += 1e-8;
    Eigen::Matrix<double, 6, 6> tmp6N_inv = tmp6N.inverse();
    Eigen::Matrix<double, 7, 7> N_dyn_d = Eigen::Matrix<double, 7, 7>::Identity() - (H_inv_d * Jw_d.transpose()) * (tmp6N_inv * Jw_d);

    Eigen::Matrix<double, 7, 1> tau_el_null_d = Eigen::Matrix<double, 7, 1>::Zero();

    if (elbow_enabled)
    {
        // 肘雅可比（double），再桥接
        Eigen::MatrixXd Jall_el_d(6, 6 + NUM_DOF);
        Jall_el_d.setZero();
        _model_rbdl->getFullJacobian(el_task, Jall_el_d);
        Eigen::Matrix<double, 3, 7> Jv_el_W_d = Jall_el_d.block<3, 7>(3, 6);

        // 肘当前位移/速度
        Eigen::Matrix<double, 3, 1> Pel_now_v_d;
        _model_rbdl->getPos(el_task, Pel_now_v_d);
        Vec3f Pel_now_f = Pel_now_v_d.cast<float>();

        Vec3f e_el_world_f = (Pelbow_des - Pel_now_f);
        Eigen::Matrix<double, 3, 1> e_el_world_d = e_el_world_f.cast<double>();
        Eigen::Matrix<double, 7, 1> qd_d;
        for (int i = 0; i < 7; i++)
            qd_d(i) = double(qd[i]);
        Eigen::Matrix<double, 3, 1> v_el_world_d = Jv_el_W_d * qd_d;

        // Eigen::Matrix<double,3,1> xdd_el_d =
        //     Eigen::Matrix<double,3,1>(double(K_EL_P),0,0).setZero(), // 下面一行直接赋值
        //     xdd_el_d = K_EL_P * e_el_world_d - K_EL_D * v_el_world_d;

        Eigen::Matrix<double, 3, 1> xdd_el_d = K_EL_P * e_el_world_d - K_EL_D * v_el_world_d;

        Eigen::Matrix<double, 3, 3> tmp_el = Jv_el_W_d * H_inv_d * Jv_el_W_d.transpose();
        tmp_el.diagonal().array() += 1e-8;
        Eigen::Matrix<double, 3, 3> Lambda_el_d = tmp_el.inverse();

        Eigen::Matrix<double, 3, 1> f_el_d = Lambda_el_d * xdd_el_d;
        Eigen::Matrix<double, 7, 1> tau_el_d = Jv_el_W_d.transpose() * f_el_d;

        static Eigen::Matrix<double, 7, 1> tau_el_null_lp_d = Eigen::Matrix<double, 7, 1>::Zero();
        Eigen::Matrix<double, 7, 1> tau_el_null_tmp_d = N_dyn_d * tau_el_d;
        if (tau_el_null_lp_d.norm() == 0.0)
            tau_el_null_lp_d = tau_el_null_tmp_d;
        tau_el_null_lp_d = double(TAU_EL_LP_ALPHA) * tau_el_null_tmp_d + (1.0 - double(TAU_EL_LP_ALPHA)) * tau_el_null_lp_d;
        tau_el_null_d = tau_el_null_lp_d;
    }

    // 轻微零空间阻尼
    Eigen::Matrix<double, 7, 1> qd_d;
    for (int i = 0; i < 7; i++)
        qd_d(i) = double(qd[i]);
    Eigen::Matrix<double, 7, 1> tau_damp_d = (-1.0) * qd_d;
    Eigen::Matrix<double, 7, 1> tau_damp_null_d = N_dyn_d * tau_damp_d;

    // ===== 7) 合成并输出（double -> float）=====
    Eigen::Matrix<double, 7, 1> tau_d = tau_task_d + Nq_d + tau_el_null_d + tau_damp_null_d;

    for (int i = 0; i < 7; i++)
    {
        double t = tau_d(i);
        // 若你有 tau_max/tau_min（double）数组，按需 clamp；这里示例不再强制引用
        // t = std::min(std::max(t, double(tau_min[i])), double(tau_max[i]));
        if (t > tau_max[i])
            t = tau_max[i];
        if (t < tau_min[i])
            t = tau_min[i];
        tau_out[i] = static_cast<float>(t);
    }
    return 0;
}

static double qd_min[7] = {-4.0, -4.0, -4.0, -4.0, -4.0, -4.0, -4.0};
static double qd_max[7] = {4.0, 4.0, 4.0, 4.0, 4.0, 4.0, 4.0};
static double q_min[7] = {
    -160.0 / 57.3, -80.0 / 57.3, -5.0 / 57.3, -140.0 / 57.3, -80.0 / 57.3, -80.0 / 57.3, -80.0 / 57.3};
static double q_max[7] = {
    60.0 / 57.3, 5.0 / 57.3, 80.0 / 57.3, -5.0 / 57.3, 80.0 / 57.3, 80.0 / 57.3, 80.0 / 57.3};
// 单臂WBC：QP求解（主：末端6D阻抗；辅：肘3D阻抗）+ 位置/速度/力矩约束
// 变量: z = [ddq(7); tau(7)]
// int wbc_single_arm_qpoases_p(
//     const float  q_in[7],
//     const float  qd_in[7],
//     END_POS      Pdes_in,           // 末端位置目标（世界系）
//     END_POS      Rdes_eulZYX,       // 末端姿态目标（ZYX）
//     const float  Kp6[6],            // 主任务 PD（在任务空间生成 xdd_cmd）
//     const float  Kd6[6],
//     float        arm_angle,         // 几何肘目标的臂型角
//     float        dt,                // 控制周期
//     float        tau_out[7]
// ){
//     using Eigen::MatrixXd; using Eigen::VectorXd; using Eigen::Matrix;
//     using Eigen::Vector3d; using Eigen::Matrix3d; using Eigen::Vector2d;
//     using Eigen::Map;

//     // ---------- 0) 常量/权重/限幅 ----------
//     constexpr int NV   = 14;         // 7 ddq + 7 tau
//     constexpr int NEQ  = 7;          // 动力学等式约束行数
//     constexpr int NVEL = 7;          // 速度不等式
//     constexpr int NPOS = 7;          // 位置不等式
//     const int     M    = NEQ + NVEL + NPOS; // 总约束行数

//     // 主任务、肘任务、关节加速度偏好的权重（可按需调整）
//     Eigen::Matrix<double,6,6> Wx = Eigen::Matrix<double,6,6>::Identity();
//     // 位置（前三维）权重大些，姿态（后三维）小些
//     for (int i=0;i<3;i++) Wx(i,i) = 1.0;
//     for (int i=3;i<6;i++) Wx(i,i) = 0.2;

//     Eigen::Matrix<double,3,3> Wel = 0.9 * Eigen::Matrix<double,3,3>::Identity(); // 肘任务权重
//     Eigen::Matrix<double,7,7>  Wq  = 0.01 * Eigen::Matrix<double,7,7>::Identity(); // ddq 正则/偏好
//     const double tau_reg = 1e-7;  // 力矩小正则，保证QP正定

//     // —— 将 float 输入转 double Vector ——
//     Eigen::Matrix<double,7,1> q, qd;
//     for(int i=0;i<7;i++){ q(i)=double(q_in[i]); qd(i)=double(qd_in[i]); }

//     // ---------- 1) 更新RBDL模型 ----------
//     RigidBodyDynamics::Math::VectorNd Q    = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_q);
//     RigidBodyDynamics::Math::VectorNd QDot = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_qdot);
//     for (int i=0;i<7;i++){ Q[6+i]=q(i); QDot[6+i]=qd(i); }
//     if (robot::num_q >= 6+7+1) Q[6+7] = 1.0;   // base quat w
//     _model_rbdl->UpdateSystem(Q, QDot);

//     const int ee = _model_rbdl->FindLinkId("L7_Link");
//     const int el = _model_rbdl->FindLinkId("L4_Link");
//     const int sh = _model_rbdl->FindLinkId("L2_Link"); // 肩作为几何参考
//     if (ee<0 || el<0 || sh<0) return -10;

//     // 当前末端（世界系）
//     Eigen::Matrix<double,3,1> pos_ee, ori_ee;
//     _model_rbdl->getPos(ee, pos_ee);
//     _model_rbdl->getOri(ee, ori_ee); // ZYX (roll=ox, pitch=oy, yaw=oz) 按你的接口

//     Vector3d Pnow(pos_ee[0],pos_ee[1],pos_ee[2]);
//     Matrix3d Rnow = eul2Rot(ori_ee[0], ori_ee[1], ori_ee[2]);

//     // 目标末端
//     Vector3d Pdes(double(Pdes_in.x), double(Pdes_in.y), double(Pdes_in.z));
//     Matrix3d Rdes = eul2Rot(double(Rdes_eulZYX.x), double(Rdes_eulZYX.y), double(Rdes_eulZYX.z));

//     // ---------- 2) 主任务：构造 err6 & xdot & xdd_cmd ----------
//     Matrix3d RErr = Rnow.transpose()*Rdes;
//     Vector3d pErr = Rnow.transpose()*(Pdes - Pnow);
//     Eigen::Matrix<double,6,1> err6 = pin_Refined::log6(RErr, pErr);

//     // 末端雅可比（世界系：[lin; ang]）
//     MatrixXd Jall(6,6+7); Jall.setZero();
//     _model_rbdl->getFullJacobian(ee, Jall);
//     Eigen::Matrix<double,6,7> Jw;
//     Jw.block<3,7>(0,0) = Jall.block<3,7>(3,6); // linear
//     Jw.block<3,7>(3,0) = Jall.block<3,7>(0,6); // angular

//     Eigen::Matrix<double,6,1> xdot = Jw * qd;

//     Eigen::Matrix<double,6,1> Kp_vec, Kd_vec;
//     for(int i=0;i<6;i++){ Kp_vec(i)=double(Kp6[i]); Kd_vec(i)=double(Kd6[i]); }
//     Eigen::Matrix<double,6,1> xdd_cmd = Kp_vec.cwiseProduct(err6) + Kd_vec.cwiseProduct(-xdot);

//     // Jdot*qd（差分近似，static 保存上一拍）
//     static Eigen::Matrix<double,6,7> Jw_prev = Eigen::Matrix<double,6,7>::Zero();
//     Eigen::Matrix<double,6,1> Jw_dot_qd = Eigen::Matrix<double,6,1>::Zero();
//     if (dt > 1e-6) { Jw_dot_qd = ((Jw - Jw_prev)/double(dt)) * qd; Jw_prev = Jw; }
//     else Jw_prev = Jw;

//     // ---------- 3) 肘任务：几何目标 + 阻抗形式 xdd_el_cmd ----------
//     // 肩/肘/腕位置
//     Eigen::Matrix<double,3,1> p_sh, p_el, p_wr;
//     _model_rbdl->getPos(sh, p_sh);
//     _model_rbdl->getPos(el, p_el);
//     _model_rbdl->getPos(ee, p_wr);
//     Vector3d P_sh(p_sh[0],p_sh[1],p_sh[2]);
//     Vector3d P_el0(p_el[0],p_el[1],p_el[2]);
//     Vector3d P_wr0(p_wr[0],p_wr[1],p_wr[2]);

//     const double l1 = (P_el0 - P_sh).norm();
//     const double l2 = (P_wr0 - P_el0).norm();

//     Vector3d sw = Pdes - P_sh; double L = sw.norm();
//     // 达界时，收缩至工作空间边界
//     if (L > l1 + l2 - 1e-4) { sw *= (l1 + l2 - 1e-4) / std::max(L,1e-9); L = sw.norm(); }

//     Vector3d elbow_vec = (L>1e-9) ? sw * (l1/L) : Vector3d(l1,0,0);
//     // 法向
//     Vector3d n(-sw.y(), sw.x(), 0.0);
//     double rateX = 5.0 * std::abs(sw.x());
//     if (rateX < 1.0) n = rateX*n + (1.0-rateX)*Vector3d(0,-sw.z(), sw.y());
//     if (n.norm()<1e-9) n = Vector3d(0,1,0);
//     n.normalize();
//     // 夹角
//     double alpha = std::acos(std::max(-1.0,std::min(1.0,(l1*l1 + L*L - l2*l2)/std::max(2*l1*L,1e-9))));
//     elbow_vec = Eigen::AngleAxisd(alpha, n) * elbow_vec;
//     if (L>1e-9) elbow_vec = Eigen::AngleAxisd(double(arm_angle), sw.normalized()) * elbow_vec;
//     Vector3d P_el_des = P_sh + elbow_vec;

//     // 肘线速度雅可比（世界）
//     MatrixXd Jall_el(6,6+7); Jall_el.setZero();
//     _model_rbdl->getFullJacobian(el, Jall_el);
//     Eigen::Matrix<double,3,7> Jel = Jall_el.block<3,7>(3,6);

//     // Jel_dot_qd（差分）
//     static Eigen::Matrix<double,3,7> Jel_prev = Eigen::Matrix<double,3,7>::Zero();
//     Eigen::Matrix<double,3,1> Jel_dot_qd = Eigen::Matrix<double,3,1>::Zero();
//     if (dt > 1e-6) { Jel_dot_qd = ((Jel - Jel_prev)/double(dt)) * qd; Jel_prev = Jel; }
//     else Jel_prev = Jel;

//     // 肘阻抗（世界系）
//     const double K_EL_P = 200;
//     const double K_EL_D = 2.0*sqrt(K_EL_P);
//     Vector3d e_el = (P_el_des - P_el0);
//     Vector3d v_el = Jel * qd;
//     Vector3d xdd_el_cmd = K_EL_P * e_el + K_EL_D * (-v_el);

//     // ---------- 4) 动力学矩阵 H、非线性项 N ----------
//     RigidBodyDynamics::Math::MatrixNd Hfull = RigidBodyDynamics::Math::MatrixNd::Zero(robot::num_qdot, robot::num_qdot);
//     CompositeRigidBodyAlgorithm(*_model_rbdl->getModel(), Q, Hfull, true);
//     RigidBodyDynamics::Math::VectorNd Nfull = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_qdot);
//     NonlinearEffects(*_model_rbdl->getModel(), Q, QDot, Nfull);

//     Eigen::Map<const Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic>> H_e(Hfull.data(), Hfull.rows(), Hfull.cols());
//     Eigen::Matrix<double,7,7> H = 0.5*(H_e.block<7,7>(6,6) + H_e.block<7,7>(6,6).transpose());
//     Eigen::Map<const Eigen::VectorXd> N_e(Nfull.data(), Nfull.size());
//     Eigen::Matrix<double,7,1> Nq = N_e.segment(6,7);

//     // ---------- 5) 构建 QP：min 0.5 z^T P z + f^T z ----------
//     MatrixXd P = MatrixXd::Zero(NV,NV);
//     VectorXd f = VectorXd::Zero(NV);

//     // 目标1：末端 6D 跟踪 -> || Jw ddq + Jw_dot_qd - xdd_cmd ||_Wx^2
//     {
//         MatrixXd A = MatrixXd::Zero(6,NV);
//         A.block(0,0,6,7) = Jw;
//         VectorXd b = xdd_cmd - Jw_dot_qd;
//         P.topLeftCorner(7,7) += A.leftCols(7).transpose() * Wx * A.leftCols(7);
//         f.head(7)            += - A.leftCols(7).transpose() * Wx * b;
//     }
//     // 目标2：肘 3D 跟踪 -> || Jel ddq + Jel_dot_qd - xdd_el_cmd ||_Wel^2
//     {
//         MatrixXd A = MatrixXd::Zero(3,NV);
//         A.block(0,0,3,7) = Jel;
//         VectorXd b = xdd_el_cmd - Jel_dot_qd;
//         P.topLeftCorner(7,7) += A.leftCols(7).transpose() * Wel * A.leftCols(7);
//         f.head(7)            += - A.leftCols(7).transpose() * Wel * b;
//     }
//     // 目标3：加速度正则/偏好（这里采用 0 偏好，可自行改成 nullspace 期望 ddq_null）
//     {
//         P.topLeftCorner(7,7) += Wq;
//         // 若有 ddq_null，可 f.head(7) += - Wq * ddq_null;
//     }
//     // 力矩正则
//     P.block<7,7>(7,7).diagonal().array() += tau_reg;

//     // ---------- 6) 约束 Az in [lbA,ubA]，lbz <= z <= ubz ----------
//     MatrixXd A = MatrixXd::Zero(M, NV);
//     VectorXd lbA = VectorXd::Zero(M), ubA = VectorXd::Zero(M);
//     VectorXd lbz = VectorXd::Constant(NV, -1e20), ubz = VectorXd::Constant(NV, 1e20);

//     // a) 动力学等式：-H ddq + tau = Nq
//     A.block(0,0,NEQ,7) = -H;
//     A.block(0,7,NEQ,7) =  Matrix<double,7,7>::Identity();
//     lbA.segment(0,NEQ) = Nq;
//     ubA.segment(0,NEQ) = Nq;

//     // b) 速度限： qd + ddq*dt ∈ [qd_min, qd_max] -> ddq*dt ∈ [qd_min-qd, qd_max-qd]
//     A.block(NEQ,0,NVEL,7) = double(dt) * Matrix<double,7,7>::Identity();
//     for (int i=0;i<7;i++){
//         lbA(NEQ + i) = qd_min[i] - qd(i);
//         ubA(NEQ + i) = qd_max[i] - qd(i);
//     }

//     // c) 位置限： q + qd*dt + 0.5*ddq*dt^2 ∈ [qmin,qmax]
//     //    -> (0.5*dt^2) ddq ∈ [qmin - q - qd*dt, qmax - q - qd*dt]
//     const double cpos = 0.5 * double(dt) * double(dt);
//     A.block(NEQ+NVEL,0,NPOS,7) = cpos * Matrix<double,7,7>::Identity();
//     for (int i=0;i<7;i++){
//         lbA(NEQ+NVEL + i) = q_min[i] - q(i) - qd(i)*double(dt);
//         ubA(NEQ+NVEL + i) = q_max[i] - q(i) - qd(i)*double(dt);
//     }

//     // d) 变量界：力矩限
//     for (int i=0;i<7;i++){
//         lbz(7+i) = tau_min[i];
//         ubz(7+i) = tau_max[i];
//     }
//     // 如需 ddq 硬限，可设置 lbz(0..6)/ubz(0..6)

//     // ---------- 7) 用 qpOASES 求解 ----------
//     static qpOASES::SQProblem solver(NV, M);
//     static bool inited = false;
//     qpOASES::Options opts; opts.setToMPC(); opts.printLevel = qpOASES::PL_NONE;
//     solver.setOptions(opts);

//     std::vector<qpOASES::real_t> Hq(NV*NV), Aq(M*NV), gq(NV), lbq(NV), ubq(NV), lbAq(M), ubAq(M);
//     eigenToRowMajorArray(P, Hq.data());
//     eigenToRowMajorArray(A, Aq.data());
//     eigenToArray(f, gq.data());
//     eigenToArray(lbz, lbq.data());
//     eigenToArray(ubz, ubq.data());
//     eigenToArray(lbA, lbAq.data());
//     eigenToArray(ubA, ubAq.data());

//     qpOASES::int_t nWSR = 30;
//     qpOASES::returnValue ret;
//     if (!inited){
//         ret = solver.init(Hq.data(), gq.data(), Aq.data(), lbq.data(), ubq.data(), lbAq.data(), ubAq.data(), nWSR);
//         inited = (ret == qpOASES::SUCCESSFUL_RETURN);
//         if (!inited) return -20;
//     } else {
//         ret = solver.hotstart(Hq.data(), gq.data(), Aq.data(), lbq.data(), ubq.data(), lbAq.data(), ubAq.data(), nWSR);
//         if (ret != qpOASES::SUCCESSFUL_RETURN){
//             // 重置再来一次
//             solver.reset();
//             nWSR = 30;
//             ret = solver.init(Hq.data(), gq.data(), Aq.data(), lbq.data(), ubq.data(), lbAq.data(), ubAq.data(), nWSR);
//             if (ret != qpOASES::SUCCESSFUL_RETURN) return -21;
//         }
//     }

//     std::vector<qpOASES::real_t> z(NV);
//     solver.getPrimalSolution(z.data());

//     // ---------- 8) 输出力矩 ----------
//     for (int i=0;i<7;i++){
//         double t = double(z[7+i]);
//         // 再一次安全夹紧
//         if (t > tau_max[i]) t = tau_max[i];
//         if (t < tau_min[i]) t = tau_min[i];
//         tau_out[i] = float(t);
//     }
//     return 0;
// }

// 单臂WBC：QP求解（主：末端6D阻抗；辅：肘3D阻抗）+ 位置/速度/力矩约束
// 变量: z = [ddq(7); tau(7)]
int wbc_single_arm_qpoases_p(
    const float q_in[7],
    const float qd_in[7],
    END_POS Pdes_in,     // 末端位置目标（世界系）
    END_POS Rdes_eulZYX, // 末端姿态目标（ZYX）
    const float Kp6[6],  // 主任务 PD（在任务空间生成 xdd_cmd）
    const float Kd6[6],
    float arm_angle, // 几何肘目标的臂型角
    float dt,        // 控制周期
    float tau_out[7])
{
    using Eigen::Map;
    using Eigen::Matrix;
    using Eigen::Matrix3d;
    using Eigen::MatrixXd;
    using Eigen::Vector2d;
    using Eigen::Vector3d;
    using Eigen::VectorXd;

    // ---------- 0) 常量/权重/限幅 ----------
    constexpr int NV = 14;           // 7 ddq + 7 tau
    constexpr int NEQ = 7;           // 动力学等式约束行数
    constexpr int NVEL = 7;          // 速度不等式
    constexpr int NPOS = 7;          // 位置不等式
    const int M = NEQ + NVEL + NPOS; // 总约束行数

    // 主任务、肘任务、关节加速度偏好的权重（可按需调整）
    Eigen::Matrix<double, 6, 6> Wx = Eigen::Matrix<double, 6, 6>::Identity();
    // 位置（前三维）权重大些，姿态（后三维）小些
    for (int i = 0; i < 3; i++)
        Wx(i, i) = 1.0;
    for (int i = 3; i < 6; i++)
        Wx(i, i) = 0.2;

    Eigen::Matrix<double, 3, 3> Wel = 1.0 * Eigen::Matrix<double, 3, 3>::Identity(); // 肘任务权重
    Eigen::Matrix<double, 7, 7> Wq = 0.01 * Eigen::Matrix<double, 7, 7>::Identity(); // ddq 正则/偏好
    const double tau_reg = 1e-7;                                                     // 力矩小正则，保证QP正定

    // —— 将 float 输入转 double Vector ——
    Eigen::Matrix<double, 7, 1> q, qd;
    for (int i = 0; i < 7; i++)
    {
        q(i) = double(q_in[i]);
        qd(i) = double(qd_in[i]);
    }

    // ---------- 1) 更新RBDL模型 ----------
    RigidBodyDynamics::Math::VectorNd Q = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_q);
    RigidBodyDynamics::Math::VectorNd QDot = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_qdot);
    for (int i = 0; i < 7; i++)
    {
        Q[6 + i] = q(i);
        QDot[6 + i] = qd(i);
    }
    if (robot::num_q >= 6 + 7 + 1)
        Q[6 + 7] = 1.0; // base quat w
    _model_rbdl->UpdateSystem(Q, QDot);

    const int ee = _model_rbdl->FindLinkId("L7_Link");
    const int el = _model_rbdl->FindLinkId("L4_Link");
    const int sh = _model_rbdl->FindLinkId("L2_Link"); // 肩作为几何参考
    if (ee < 0 || el < 0 || sh < 0)
        return -10;

    // 当前末端（世界系）
    Eigen::Matrix<double, 3, 1> pos_ee, ori_ee;
    _model_rbdl->getPos(ee, pos_ee);
    _model_rbdl->getOri(ee, ori_ee); // ZYX (roll=ox, pitch=oy, yaw=oz) 按你的接口

    Vector3d Pnow(pos_ee[0], pos_ee[1], pos_ee[2]);
    Matrix3d Rnow = eul2Rot(ori_ee[0], ori_ee[1], ori_ee[2]);

    // 目标末端
    Vector3d Pdes(double(Pdes_in.x), double(Pdes_in.y), double(Pdes_in.z));
    Matrix3d Rdes = eul2Rot(double(Rdes_eulZYX.x), double(Rdes_eulZYX.y), double(Rdes_eulZYX.z));

    // ---------- 2) 主任务：构造 err6 & xdot & xdd_cmd ----------
    Matrix3d RErr = Rnow.transpose() * Rdes;
    Vector3d pErr = Rnow.transpose() * (Pdes - Pnow);
    Eigen::Matrix<double, 6, 1> err6 = pin_Refined::log6(RErr, pErr);

    // 末端雅可比（世界系：[lin; ang]）
    MatrixXd Jall(6, 6 + 7);
    Jall.setZero();
    _model_rbdl->getFullJacobian(ee, Jall);
    Eigen::Matrix<double, 6, 7> Jw;
    Jw.block<3, 7>(0, 0) = Jall.block<3, 7>(3, 6); // linear
    Jw.block<3, 7>(3, 0) = Jall.block<3, 7>(0, 6); // angular

    Eigen::Matrix<double, 6, 1> xdot = Jw * qd;

    Eigen::Matrix<double, 6, 1> Kp_vec, Kd_vec;
    for (int i = 0; i < 6; i++)
    {
        Kp_vec(i) = double(Kp6[i]);
        Kd_vec(i) = double(Kd6[i]);
    }
    Eigen::Matrix<double, 6, 1> xdd_cmd = Kp_vec.cwiseProduct(err6) + Kd_vec.cwiseProduct(-xdot);

    // Jdot*qd（差分近似，static 保存上一拍）
    static Eigen::Matrix<double, 6, 7> Jw_prev = Eigen::Matrix<double, 6, 7>::Zero();
    Eigen::Matrix<double, 6, 1> Jw_dot_qd = Eigen::Matrix<double, 6, 1>::Zero();
    if (dt > 1e-6)
    {
        Jw_dot_qd = ((Jw - Jw_prev) / double(dt)) * qd;
        Jw_prev = Jw;
    }
    else
        Jw_prev = Jw;

    // ---------- 3) 肘任务：几何目标 + 阻抗形式 xdd_el_cmd ----------
    // 肩/肘/腕位置
    Eigen::Matrix<double, 3, 1> p_sh, p_el, p_wr;
    _model_rbdl->getPos(sh, p_sh);
    _model_rbdl->getPos(el, p_el);
    _model_rbdl->getPos(ee, p_wr);
    Vector3d P_sh(p_sh[0], p_sh[1], p_sh[2]);
    Vector3d P_el0(p_el[0], p_el[1], p_el[2]);
    Vector3d P_wr0(p_wr[0], p_wr[1], p_wr[2]);

    const double l1 = (P_el0 - P_sh).norm();
    const double l2 = (P_wr0 - P_el0).norm();

    Vector3d sw = Pdes - P_sh;
    double L = sw.norm();
    // 达界时，收缩至工作空间边界
    if (L > l1 + l2 - 1e-4)
    {
        sw *= (l1 + l2 - 1e-4) / std::max(L, 1e-9);
        L = sw.norm();
    }

    Vector3d elbow_vec = (L > 1e-9) ? sw * (l1 / L) : Vector3d(l1, 0, 0);
    // 法向
    Vector3d n(-sw.y(), sw.x(), 0.0);
    double rateX = 5.0 * std::abs(sw.x());
    if (rateX < 1.0)
        n = rateX * n + (1.0 - rateX) * Vector3d(0, -sw.z(), sw.y());
    if (n.norm() < 1e-9)
        n = Vector3d(0, 1, 0);
    n.normalize();
    // 夹角
    double alpha = std::acos(std::max(-1.0, std::min(1.0, (l1 * l1 + L * L - l2 * l2) / std::max(2 * l1 * L, 1e-9))));
    elbow_vec = Eigen::AngleAxisd(alpha, n) * elbow_vec;
    if (L > 1e-9)
        elbow_vec = Eigen::AngleAxisd(double(arm_angle), sw.normalized()) * elbow_vec;
    Vector3d P_el_des = P_sh + elbow_vec;

    // 肘线速度雅可比（世界）
    MatrixXd Jall_el(6, 6 + 7);
    Jall_el.setZero();
    _model_rbdl->getFullJacobian(el, Jall_el);
    Eigen::Matrix<double, 3, 7> Jel = Jall_el.block<3, 7>(3, 6);

    // Jel_dot_qd（差分）
    static Eigen::Matrix<double, 3, 7> Jel_prev = Eigen::Matrix<double, 3, 7>::Zero();
    Eigen::Matrix<double, 3, 1> Jel_dot_qd = Eigen::Matrix<double, 3, 1>::Zero();
    if (dt > 1e-6)
    {
        Jel_dot_qd = ((Jel - Jel_prev) / double(dt)) * qd;
        Jel_prev = Jel;
    }
    else
        Jel_prev = Jel;

    // 肘阻抗（世界系）
    const double K_EL_P = 100.0;
    const double K_EL_D = 2.0 * sqrt(K_EL_P);
    Vector3d e_el = (P_el_des - P_el0);
    Vector3d v_el = Jel * qd;
    Vector3d xdd_el_cmd = K_EL_P * e_el + K_EL_D * (-v_el);

    // ---------- 动态调整权重：若误差很大，则弱化主/肘任务权重 ----------
    {
        // 参数（可调）
        const double POS_LOW = 0.02;  // m   -> 低于此认为位置误差小
        const double POS_HIGH = 0.20; // m   -> 超过此认为位置误差很大
        const double ANG_LOW = 0.02;  // rad -> 姿态误差低阈
        const double ANG_HIGH = 0.40; // rad -> 姿态误差高阈
        const double EL_LOW = 0.02;   // m   -> 肘误差低阈
        const double EL_HIGH = 0.20;  // m   -> 肘误差高阈

        const double MIN_SCALE_MAIN = 0.05; // 主任务最小缩放
        const double MIN_SCALE_EL = 0.05;   // 肘任务最小缩放

        // 计算主任务误差度量（线性 + 0.5*角度）
        double pos_err = err6.block<3, 1>(0, 0).norm(); // 任务空间线性错误（body frame）
        double ang_err = err6.block<3, 1>(3, 0).norm(); // 角误差量
        double main_err = pos_err + 0.5 * ang_err;

        // 将 main_err 映射到缩放因子 [MIN_SCALE_MAIN, 1.0]
        double main_low = POS_LOW + 0.5 * ANG_LOW;
        double main_high = POS_HIGH + 0.5 * ANG_HIGH;
        double t_main = 0.0;
        if (main_err <= main_low)
            t_main = 0.0;
        else if (main_err >= main_high)
            t_main = 1.0;
        else
            t_main = (main_err - main_low) / (main_high - main_low);
        double alpha_main = 1.0 - t_main * (1.0 - MIN_SCALE_MAIN); // 1 -> MIN_SCALE_MAIN

        // 肘误差
        double elbow_err = e_el.norm();
        double t_el = 0.0;
        if (elbow_err <= EL_LOW)
            t_el = 0.0;
        else if (elbow_err >= EL_HIGH)
            t_el = 1.0;
        else
            t_el = (elbow_err - EL_LOW) / (EL_HIGH - EL_LOW);
        double alpha_el = 1.0 - t_el * (1.0 - MIN_SCALE_EL);

        // 应用缩放（不改变原始矩阵其它结构，只缩放对角）
        // 注意：Wx 是 6x6，对线性/角分别缩放（保持它们各自的比值）
        for (int i = 0; i < 3; i++)
            Wx(i, i) *= alpha_main;
        for (int i = 3; i < 6; i++)
            Wx(i, i) *= alpha_main;

        Wel *= alpha_el; // 3x3 缩放整个肘权重矩阵
        // （调试时可以打印 alpha_main/alpha_el）
    }

    // ---------- 4) 动力学矩阵 H、非线性项 N ----------
    RigidBodyDynamics::Math::MatrixNd Hfull = RigidBodyDynamics::Math::MatrixNd::Zero(robot::num_qdot, robot::num_qdot);
    CompositeRigidBodyAlgorithm(*_model_rbdl->getModel(), Q, Hfull, true);
    RigidBodyDynamics::Math::VectorNd Nfull = RigidBodyDynamics::Math::VectorNd::Zero(robot::num_qdot);
    NonlinearEffects(*_model_rbdl->getModel(), Q, QDot, Nfull);

    Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> H_e(Hfull.data(), Hfull.rows(), Hfull.cols());
    Eigen::Matrix<double, 7, 7> H = 0.5 * (H_e.block<7, 7>(6, 6) + H_e.block<7, 7>(6, 6).transpose());
    Eigen::Map<const Eigen::VectorXd> N_e(Nfull.data(), Nfull.size());
    Eigen::Matrix<double, 7, 1> Nq = N_e.segment(6, 7);

    // ---------- 5) 构建 QP：min 0.5 z^T P z + f^T z ----------
    MatrixXd P = MatrixXd::Zero(NV, NV);
    VectorXd f = VectorXd::Zero(NV);

    // 目标1：末端 6D 跟踪 -> || Jw ddq + Jw_dot_qd - xdd_cmd ||_Wx^2
    {
        MatrixXd A = MatrixXd::Zero(6, NV);
        A.block(0, 0, 6, 7) = Jw;
        VectorXd b = xdd_cmd - Jw_dot_qd;
        P.topLeftCorner(7, 7) += A.leftCols(7).transpose() * Wx * A.leftCols(7);
        f.head(7) += -A.leftCols(7).transpose() * Wx * b;
    }
    // 目标2：肘 3D 跟踪 -> || Jel ddq + Jel_dot_qd - xdd_el_cmd ||_Wel^2
    {
        MatrixXd A = MatrixXd::Zero(3, NV);
        A.block(0, 0, 3, 7) = Jel;
        VectorXd b = xdd_el_cmd - Jel_dot_qd;
        P.topLeftCorner(7, 7) += A.leftCols(7).transpose() * Wel * A.leftCols(7);
        f.head(7) += -A.leftCols(7).transpose() * Wel * b;
    }
    // 目标3：加速度正则/偏好（这里采用 0 偏好，可自行改成 nullspace 期望 ddq_null）
    {
        P.topLeftCorner(7, 7) += Wq;
        // 若有 ddq_null，可 f.head(7) += - Wq * ddq_null;
    }
    // 力矩正则
    P.block<7, 7>(7, 7).diagonal().array() += tau_reg;

    // ---------- 6) 约束 Az in [lbA,ubA]，lbz <= z <= ubz ----------
    MatrixXd A = MatrixXd::Zero(M, NV);
    VectorXd lbA = VectorXd::Zero(M), ubA = VectorXd::Zero(M);
    VectorXd lbz = VectorXd::Constant(NV, -1e20), ubz = VectorXd::Constant(NV, 1e20);

    // a) 动力学等式：-H ddq + tau = Nq
    A.block(0, 0, NEQ, 7) = -H;
    A.block(0, 7, NEQ, 7) = Matrix<double, 7, 7>::Identity();
    lbA.segment(0, NEQ) = Nq;
    ubA.segment(0, NEQ) = Nq;

    // b) 速度限： qd + ddq*dt ∈ [qd_min, qd_max] -> ddq*dt ∈ [qd_min-qd, qd_max-qd]
    A.block(NEQ, 0, NVEL, 7) = double(dt) * Matrix<double, 7, 7>::Identity();
    for (int i = 0; i < 7; i++)
    {
        lbA(NEQ + i) = qd_min[i] - qd(i);
        ubA(NEQ + i) = qd_max[i] - qd(i);
    }

    // c) 位置限： q + qd*dt + 0.5*ddq*dt^2 ∈ [qmin,qmax]
    //    -> (0.5*dt^2) ddq ∈ [qmin - q - qd*dt, qmax - q - qd*dt]
    const double cpos = 0.5 * double(dt) * double(dt);
    A.block(NEQ + NVEL, 0, NPOS, 7) = cpos * Matrix<double, 7, 7>::Identity();
    for (int i = 0; i < 7; i++)
    {
        lbA(NEQ + NVEL + i) = q_min[i] - q(i) - qd(i) * double(dt);
        ubA(NEQ + NVEL + i) = q_max[i] - q(i) - qd(i) * double(dt);
    }

    // d) 变量界：力矩限
    for (int i = 0; i < 7; i++)
    {
        lbz(7 + i) = tau_min[i];
        ubz(7 + i) = tau_max[i];
    }
    // 如需 ddq 硬限，可设置 lbz(0..6)/ubz(0..6)

    // ---------- 7) 用 qpOASES 求解 ----------
    static qpOASES::SQProblem solver(NV, M);
    static bool inited = false;
    qpOASES::Options opts;
    opts.setToMPC();
    opts.printLevel = qpOASES::PL_NONE;
    solver.setOptions(opts);

    std::vector<qpOASES::real_t> Hq(NV * NV), Aq(M * NV), gq(NV), lbq(NV), ubq(NV), lbAq(M), ubAq(M);
    eigenToRowMajorArray(P, Hq.data());
    eigenToRowMajorArray(A, Aq.data());
    eigenToArray(f, gq.data());
    eigenToArray(lbz, lbq.data());
    eigenToArray(ubz, ubq.data());
    eigenToArray(lbA, lbAq.data());
    eigenToArray(ubA, ubAq.data());

    qpOASES::int_t nWSR = 50;
    qpOASES::returnValue ret;
    if (!inited)
    {
        ret = solver.init(Hq.data(), gq.data(), Aq.data(), lbq.data(), ubq.data(), lbAq.data(), ubAq.data(), nWSR);
        inited = (ret == qpOASES::SUCCESSFUL_RETURN);
        if (!inited)
            return -20;
    }
    else
    {
        ret = solver.hotstart(Hq.data(), gq.data(), Aq.data(), lbq.data(), ubq.data(), lbAq.data(), ubAq.data(), nWSR);
        if (ret != qpOASES::SUCCESSFUL_RETURN)
        {
            // 重置再来一次
            solver.reset();
            nWSR = 200;
            ret = solver.init(Hq.data(), gq.data(), Aq.data(), lbq.data(), ubq.data(), lbAq.data(), ubAq.data(), nWSR);
            if (ret != qpOASES::SUCCESSFUL_RETURN)
                return -21;
        }
    }

    std::vector<qpOASES::real_t> z(NV);
    solver.getPrimalSolution(z.data());

    // ---------- 8) 输出力矩 ----------
    for (int i = 0; i < 7; i++)
    {
        double t = double(z[7 + i]);
        // 再一次安全夹紧
        if (t > tau_max[i])
            t = tau_max[i];
        if (t < tau_min[i])
            t = tau_min[i];
        tau_out[i] = float(t);
    }
    return 0;
}

#else

void rbdl_test(void)
{
}

int ik_rbdl(END_POS end_pos, END_POS end_att, float q_out[6]) // input rad
{

    return 0;
}

int fk_rbdl(float q_in[6], END_POS *end_pos, END_POS *end_att)
{

    return 0;
}
#endif
