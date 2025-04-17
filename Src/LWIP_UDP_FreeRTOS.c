#include "LWIP_UDP_FreeRTOS.h"
#include <string.h>
#include "main.h"
#include "lwip/udp.h"
#include "FreeRTOS.h"
#include "task.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
//#define UDP_SERVER_PORT 9000 /* define the UDP local connection port */
//#define UDP_CLIENT_PORT 9001 /* define the UDP remote connection port */

#define SERVER_PORT 9001 // 端口号
#define REMOTE_PORT 9000 // 端口号

uint8_t REMOTE_ADDRESS[4] = {192,168,1,100};
//uint8_t REMOTE_ADDRESS[4] = {169,254,239,188};

struct udp_pcb *udpecho_pcb;
 err_t err;

void udp_task_run(void) 
{
    struct pbuf *udp_tx_buf;

    /*创建一个pbuf数据包*/
   

    /* Create a new UDP control block  */
    udpecho_pcb = udp_new();

    if (udpecho_pcb)
    {
        /* Bind the upcb to the UDP_PORT port */
        /* Using IP_ADDR_ANY allow the upcb to be used by any local interface */
        
        /* 绑定本地端口号 */
        err = udp_bind(udpecho_pcb, IP_ADDR_ANY, SERVER_PORT);
        
        /*设置远端连接信息*/
        IP4_ADDR(&udpecho_pcb->remote_ip, REMOTE_ADDRESS[0], REMOTE_ADDRESS[1], REMOTE_ADDRESS[2], REMOTE_ADDRESS[3]);
        udpecho_pcb->remote_port = REMOTE_PORT;
        
        if (err == ERR_OK)
        {
                /* Set a receive callback for the upcb */
                udp_recv(udpecho_pcb, Server_Receive_Callback, NULL);
        }
        else
        {
                udp_remove(udpecho_pcb);
        } 
    }

    while (1) 
    {
//        udp_tx_buf = pbuf_alloc(PBUF_TRANSPORT, sizeof(UDP_tx_data), PBUF_POOL);
//        pbuf_take(udp_tx_buf, UDP_tx_data, sizeof(UDP_tx_data));
//        udp_send(udpecho_pcb, udp_tx_buf);
//        pbuf_free(udp_tx_buf);
//				system_monitor.lwip_send_cnt++;
        vTaskDelay(1);
    }
}
void Server_Receive_Callback(void *arg, struct udp_pcb *upcb, struct pbuf *p_rx_buf, const ip_addr_t *addr, u16_t port)
{
    if(p_rx_buf->payload != NULL)
    {
				//数据接收
        memcpy(UDP_rx_data, p_rx_buf->payload, p_rx_buf->len);
			
        //绑定远程客户端IP地址
        udp_connect(upcb, addr, REMOTE_PORT);
       
			//定义发送数据的缓冲区，并申请空间，COPY数据到缓冲区（自己定义要发送的全局变量数据）
			struct pbuf *p_tx_buf;
			p_tx_buf = pbuf_alloc(PBUF_TRANSPORT, sizeof(UDP_tx_data), PBUF_POOL);
			pbuf_take(p_tx_buf, UDP_tx_data, sizeof(UDP_tx_data));
//			p_tx_buf = pbuf_alloc(PBUF_TRANSPORT, sizeof(UDP_tx_data), PBUF_POOL);
//			pbuf_take(p_tx_buf, UDP_rx_data, sizeof(UDP_tx_data));
			udp_send(upcb, p_tx_buf);
			
			my_system_monitor.rate_cnt[VISION_REC_LWIP]++;	
		
			
		/***********************************************接收***********************************************************/
			memcpy(&vision_data_recieve.cur_pos_x,&UDP_rx_data[0],4);//视觉定位
			memcpy(&vision_data_recieve.cur_pos_y,&UDP_rx_data[4],4);
			memcpy(&vision_data_recieve.cur_w,&UDP_rx_data[8],4);
		  
			memcpy(&vision_data_recieve.des_pos_x,&UDP_rx_data[12],4);//视觉规划
			memcpy(&vision_data_recieve.des_pos_y,&UDP_rx_data[16],4);
			memcpy(&vision_data_recieve.Vx,&UDP_rx_data[20],4);
			memcpy(&vision_data_recieve.Vy,&UDP_rx_data[24],4);	
			
			memcpy(&aim_data_recieve.chassis_yaw,&UDP_rx_data[28],4);//视觉自瞄
			memcpy(&aim_data_recieve.aim_yaw,&UDP_rx_data[32],4);
//			memcpy(&aim_data_recieve.aim_pitch,&UDP_rx_data[36],4);
//			memcpy(&aim_data_recieve.aim_pos,&UDP_rx_data[40],4);
			
			memcpy(&vision_data_recieve.joy_Vx,&UDP_rx_data[44],4);//视觉遥控器手操速度 //写限幅了
			memcpy(&vision_data_recieve.joy_Vy,&UDP_rx_data[48],4);
			memcpy(&vision_data_recieve.joy_w,&UDP_rx_data[52],4);
			
			memcpy(&vision_remote_data[0],&UDP_rx_data[56],10);//视觉遥控器按键
			
		/************************************************发送***********************************************************/
			UDP_tx_data[0] = 0x66;
			UDP_tx_data[1] = vision_data_auto.choose_path_num;//路径规划下第几段路径
			
			memcpy(&UDP_tx_data[2],&stFollowerWheel.robot_pos_x,4);//随动轮得到的坐标
			memcpy(&UDP_tx_data[6],&stFollowerWheel.robot_pos_y,4);
			
			memcpy(&UDP_tx_data[10],&dt35_now.robot_y1_vision,4);//dt35得到离墙距离 //前
			memcpy(&UDP_tx_data[14],&dt35_now.robot_y2_vision,4);//后
			memcpy(&UDP_tx_data[18],&dt35_now.robot_x2_vision,4);//左
			memcpy(&UDP_tx_data[22],&dt35_now.robot_x1_vision,4);//右
			
			memcpy(&UDP_tx_data[26],&stRobot.stVelt_global.fpVx,4);
			memcpy(&UDP_tx_data[30],&stRobot.stVelt_global.fpVy,4);
			memcpy(&UDP_tx_data[34],&stRobot.stVelt_global.fpW,4);
			
			memcpy(&UDP_tx_data[38],&gyro_data.a_x,4);
			memcpy(&UDP_tx_data[42],&gyro_data.a_y,4);
			
			UDP_tx_data[46] = 0x99;
			
			
			
			
			
			//释放发送缓冲区,并释放UDP连接以便接受新的客户端
			pbuf_free(p_tx_buf);
        udp_disconnect(upcb);
        
    }
    //释放接收缓冲区
    pbuf_free(p_rx_buf);

}

