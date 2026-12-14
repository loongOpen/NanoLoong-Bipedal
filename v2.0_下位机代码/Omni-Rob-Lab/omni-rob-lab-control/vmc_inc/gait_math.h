#ifndef __GAIT_MATH_H__
#define __GAIT_MATH_H__
#include "base_struct.h"
#include "math.h"
#define TAN_MAP_RES     0.003921569f     /* (smallest non-zero value in table) */
#define RAD_PER_DEG     0.017453293f
#define TAN_MAP_SIZE    256
#define MY_PPPIII   3.14159f
#define MY_PPPIII_HALF   1.570796f

#define ABS(x) ( (x)>0?(x):-(x) )
#define LIMIT( x,min,max ) ( (x) < (min)  ? (min) : ( (x) > (max) ? (max) : (x) ) )
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))

//-----------------------------------common math-----------------------
float sindw(float in);
float cosdw(float in);
float To_180_degreesw(float x);
float To_360_degreesw(float x);
float limitw(float x,float min,float max);
float deadw(float x,float zoom);
float my_abs(float f);
float fast_atan2(float y, float x);
float my_atan(float x, float y);
float my_pow(float a);
float my_sqrt(float number);
double mx_sin(double rad);
double my_sin(double rad);
float my_cos(double rad);
float my_deathzoom(float x,float zoom);
float my_deathzoom_2(float x,float zoom);
float my_deathzoom_rc(float x,float zoom);
float limit_mine(float x,float zoom);
float limit_mine2(float x,float min,float max);
float To_180_degrees(float x);
float my_pow_2_curve(float in,float a,float max);
float fast_sqrt(float number);
float cosd(double in);
float tand(double in);
float sqrtd(double in);
float sind(float in);
float dead(float x,float zoom);
void invet22(const float A[4], float *dA, float inA[4]);
void invet33(const float A[9], float *dA, float inA[9]);
char estimate_end_state_7dof(char arm,float dt);
//----------------------------------RT Matrix math---------------------
void converV_n_to_bw(Vect3 vn,Vect3* vb);
void converV_n_to_bw_noroll(Vect3 vn,Vect3* vb);
void converV_b_to_legw(int id,Vect3 vb,Vect3* vl);
void converV_b_to_leg_ow(char leg,float xb,float yb,float zb,float *xl,float *yl,float *zl);
void converV_leg_to_bw(int id,Vect3 vl,Vect3* vb);
void converV_b_to_nw_noroll(Vect3 vb,Vect3* vn);
void converV_b_to_nw(Vect3 vb,Vect3* vn);
void force_n_to_bw(Vect3 fn,Vect3* fb);
void converV_b_to_n_RTw(float RT[3][3], float yaw, float xb,float yb,float zb,float *xn,float *yn,float *zn);
void converV_n_to_b_w_yaWww(float yaw,float xn,float yn,float zn,float *xb,float *yb,float *zb);
void mat_trans(float src[3][3],float dis[3][3]);
void converV_n_to_b(float xn,float yn,float zn,float *xb,float *yb,float *zb);
void converV_n_to_b_noroll(float xn,float yn,float zn,float *xb,float *yb,float *zb);
void converV_n_to_b_RT(float RT[3][3],float yaw,float xn,float yn,float zn,float *xb,float *yb,float *zb);
void converV_n_to_b_w_yaw(float yaw,float xn,float yn,float zn,float *xb,float *yb,float *zb);
void converV_b_to_leg(char leg,float xb,float yb,float zb,float *xl,float *yl,float *zl);
void converV_leg_to_b(char leg,float xl,float yl,float zl,float *xb,float *yb,float *zb);
void converV_b_to_n(float xb,float yb,float zb,float *xn,float *yn,float *zn);
void converV_b_to_n_RT(float RT[3][3], float yaw, float xb,float yb,float zb,float *xn,float *yn,float *zn);
void force_n_to_bw_noroll(Vect3 fn,Vect3* fb);
void converV_n_to_g(Vect3 vn, Vect3* vb);
void converV_g_to_n(Vect3 vn, Vect3* vb);
void matrx33_mult_vect2(float matrix[2][2], Vect3 src, Vect3* dir);
void vect3_2_cross(Vect3 w, float cross[3][3]);
void matrx33_mult_vect3(float matrix[3][3], Vect3 src, Vect3* dir);
void matrx33_mult_matrx33(float matrix1[3][3], float matrix2[3][3], float matrixo[3][3]);
void rotate_vect3_with_yaw(END_POS point, END_POS *point_n, float yaw);
float converV_n_to_b_w_yaw_temp(float att_rt_use[3], float xn, float yn, float zn, float *xb, float *yb, float *zb);
//------------------------------------Filter math-----------------------------------------------------------
#define F_PI 3.1415926
#define LPF_COF_05Hz  1.0f/(2*F_PI*0.5)
#define LPF_COF_1t5Hz  1.0f/(2*F_PI*3)
#define LPF_COF_5t10Hz  1.0f/(2*F_PI*7)
#define LPF_COF_10t15Hz  1.0f/(2*F_PI*12)
#define LPF_COF_15t20Hz  1.0f/(2*F_PI*17)
#define LPF_COF_20t25Hz  1.0f/(2*F_PI*22)
#define LPF_COF_25t30Hz  1.0f/(2*F_PI*27)
#define LPF_COF_30t50Hz  1.0f/(2*F_PI*40)
#define LPF_COF_50t70Hz  1.0f/(2*F_PI*60)
#define LPF_COF_70t100Hz  1.0f/(2*F_PI*80)
#define LPF_COF_100tHz  1.0f/(2*F_PI*100)
#define MED_WIDTH_NUM 100
#define MED_FIL_ITEM  100


void DigitalLPF(float in, float* out, float cutoff_freq, float dt);
void swap(float *a, float *b);
#endif

