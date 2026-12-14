#include <unistd.h>
#include "spi_node.h"
#include "can.h"
#include "stdio.h"
#if 1//tinker-RLBoyV3
void motor_data_convert_tx(float dt){
    for (int i = 0; i < MAX_MEM_CHANNLE; i++)
    {
        spi_tx.q_set[0][i] = leg_motor_all.q_set[i];
        spi_tx.dq_set[0][i] = leg_motor_all.qd_set[i];
        spi_tx.q_reset[0][i] = leg_motor_all.q_reset[i];
        spi_tx.tau_ff[0][i] = leg_motor_all.set_t[i] * mem_connect * vmc_all.param.soft_weight;
        spi_tx.max_i[0][i] = leg_motor_all.max_t[i];
        spi_tx.kp[0][i] = (leg_motor_all.kp[i]) * vmc_all.param.soft_weight;
        spi_tx.ki[0][i] = leg_motor_all.ki[i] * vmc_all.param.soft_weight;
        spi_tx.kd[0][i] = (leg_motor_all.kd[i]) * vmc_all.param.soft_weight;
        spi_tx.stiff[0][i] = leg_motor_all.stiff[i];
        spi_tx.reser_q_div[0][i] = leg_motor_all.reset_q_div[i]; // new doghome

        spi_tx.q_set[1][i] = leg_motor_all.q_set[i+10];
        spi_tx.dq_set[1][i] = leg_motor_all.qd_set[i+10];
        spi_tx.q_reset[1][i] = leg_motor_all.q_reset[i+10];
        spi_tx.tau_ff[1][i] = leg_motor_all.set_t[i+10] * mem_connect * vmc_all.param.soft_weight;
        spi_tx.max_i[1][i] = leg_motor_all.max_t[i+10];
        spi_tx.kp[1][i] = (leg_motor_all.kp[i+10]) * vmc_all.param.soft_weight;
        spi_tx.ki[1][i] = leg_motor_all.ki[i+10] * vmc_all.param.soft_weight;
        spi_tx.kd[1][i] = (leg_motor_all.kd[i+10]) * vmc_all.param.soft_weight;
        spi_tx.stiff[1][i] = leg_motor_all.stiff[i+10];
        spi_tx.reser_q_div[1][i] = leg_motor_all.reset_q_div[i+10]; // new doghome

        spi_tx.q_set[2][i] = leg_motor_all.q_set_servo_out[i];
         spi_tx.tau_ff[2][i] =
             leg_motor_all.t_set_servo[i] * mem_connect * vmc_all.param.soft_weight;
         spi_tx.kp[2][i] =
             leg_motor_all.kp_servo[i] * vmc_all.param.soft_weight;
         spi_tx.kd[2][i] =
             leg_motor_all.kd_servo[i] * vmc_all.param.soft_weight;
         spi_tx.stiff[2][i] = leg_motor_all.stiff_servo[i];
         spi_tx.reser_q_div[2][i] =
             leg_motor_all.reset_q_div_servo[i];

         // CAN4 / can3：右上肢
         spi_tx.q_set[3][i] = leg_motor_all.q_set_servo_out[i + 10];
         spi_tx.tau_ff[3][i] =
             leg_motor_all.t_set_servo[i + 10] * mem_connect * vmc_all.param.soft_weight;
         spi_tx.kp[3][i] =
             leg_motor_all.kp_servo[i + 10] * vmc_all.param.soft_weight;
         spi_tx.kd[3][i] =
             leg_motor_all.kd_servo[i + 10] * vmc_all.param.soft_weight;
         spi_tx.stiff[3][i] = leg_motor_all.stiff_servo[i + 10];
         spi_tx.reser_q_div[3][i] =
             leg_motor_all.reset_q_div_servo[i + 10];
    }
    // printf("spi_tx.kp[1][0]=%f\n",spi_tx.kp[1][0]);
    // for(int i=0;i<20;i++)
    //     printf("%d kp=%f\n",i,leg_motor_all.kp[i]);
}

void motor_data_convert_rx(float dt){
    for (int i = 0; i < MAX_MEM_CHANNLE; i++)
    {
        leg_motor_all.connect_motor[i] = spi_rx.connect_motor[0][i];
        leg_motor_all.motor_temp[i] = spi_rx.temp[0][i];
        leg_motor_all.ready[i] = spi_rx.ready[0][i];
        leg_motor_all.q_now[i] = spi_rx.q[0][i];
        leg_motor_all.qd_now[i] = spi_rx.dq[0][i];
        leg_motor_all.t_now[i] = spi_rx.tau[0][i];

        leg_motor_all.connect_motor[i+10] = spi_rx.connect_motor[1][i];
        leg_motor_all.motor_temp[i+10] = spi_rx.temp[1][i];
        leg_motor_all.ready[i+10] = spi_rx.ready[1][i];
        leg_motor_all.q_now[i+10] = spi_rx.q[1][i];
        leg_motor_all.qd_now[i+10] = spi_rx.dq[1][i];
        leg_motor_all.t_now[i+10] = spi_rx.tau[1][i];

        // CAN3 / 左上肢
        leg_motor_all.q_servo[i] = spi_rx.q[2][i];
        leg_motor_all.qd_servo[i] = spi_rx.dq[2][i];
        leg_motor_all.t_servo[i] = spi_rx.tau[2][i];
        leg_motor_all.connect_motor_servo[i] = spi_rx.connect_motor[2][i];
        leg_motor_all.motor_temp_servo[i] = spi_rx.temp[2][i];

        // CAN4 / 右上肢
        leg_motor_all.q_servo[i + 10] = spi_rx.q[3][i];
        leg_motor_all.qd_servo[i + 10] = spi_rx.dq[3][i];
        leg_motor_all.t_servo[i + 10] = spi_rx.tau[3][i];
        leg_motor_all.connect_motor_servo[i + 10] = spi_rx.connect_motor[3][i];
        leg_motor_all.motor_temp_servo[i + 10] = spi_rx.temp[3][i];
    }
}
#endif
