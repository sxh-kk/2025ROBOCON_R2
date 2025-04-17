#include "path.h"
#include "ROBOT.h"
#include "math_function.h"

uint8_t P_Num,W_Num;
float Ts = 0.001;         // 采样时间（和帧率保持一致）0.001s 就是 1ms
float t_run = 0.0f;        // 当前控制过程已经运行的总时间
float t_rotation = 0.0f;   // 旋转运行时间
uint8_t flag_rotation=0;

uint8_t flag_record = 0;
float StartX, StartY, StartQ, DELTA_X, DELTA_Y, DELTA_Q;
fp32 t1, t2, t3, t4, t5, t6, t7, t8;

void SET_NAV_PATH_PERMUTATION(uint8_t number) //唯一接口，别的方式开启路径可能会由于run_time、P_Num、W_Num和flag_rotation不清零而出错
{
	st_nav.auto_path.number_permutation = number;  
	st_nav.nav_state = NAV_PERMUTATION_PATH;        
	st_nav.auto_path.run_time = 0;    
	st_nav.auto_path.rotation_time = 0; 
	st_nav.auto_path.run_Sumtime = 0;   
	path_state = PATH_ONGOING;               
	flag_permutation_path = 1;  
	flag_rotation = 0;
	P_Num=0;
	W_Num=0;
	
	st_nav.auto_path.pos_pid.x.fpSumE = 0;
	st_nav.auto_path.pos_pid.y.fpSumE = 0;
	st_nav.auto_path.pos_pid.w.fpSumE = 0;
}

void SET_NAV_PATH_AUTO(uint8_t number)  //唯一接口，别的方式开启路径可能会由于run_time不清零而出错
{
	st_nav.auto_path.number = number;
	st_nav.nav_state = NAV_AUTO_PATH;
	st_nav.auto_path.run_time = 0;
	path_state = PATH_ONGOING;
	flag_record = 1;
}

void SET_NAV_PATH_VISION(uint8_t number)//切换不同的视觉路径 发送选择的路径数字
{
	vision_data_auto.choose_path_num = number;
	st_nav.nav_state = NAV_VISION;
	flag_lock = 1;
}


//void SET_NAV_VISION_PATH(void)
//{
//	st_nav.nav_state = NAV_AUTO_PATH;


/*********************************************************************************************************
函数名称：void path_permutation_choose(ST_Nav *p_nav)
函数功能：选择路径组合
输入:     组合路径序号：st_nav.auto_path.number_permutation
备注:     还未进行组合路径编写 现只给出框架             
**********************************************************************************************************/ 
void path_permutation_choose(ST_Nav *p_nav)
{
  switch (p_nav->auto_path.number_permutation)
	{
		case 0:
		// none
		 break;
		case 1:
		Path_Permutation_Set_1(&Path_Permuta,p_nav);
		 break;
		case 2:
		Path_Permutation_Set_2(&Path_Permuta,p_nav);
		 break;
		case 3:
		Path_Permutation_Set_3(&Path_Permuta,p_nav);
		default:
			
		 break;
	
  }
	
}

//导航测试用自动路径
void Path_Permutation_Set_1(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav)
{
	ST_VECTOR Point_Start[10]; //路程起始坐标
	ST_VECTOR Point_Inc[10]; //路程变化量
	ST_VECTOR V_Start[10];   //速度起始点
	ST_VECTOR V_End[10];     //速度终止点
	PATH_TYPE Path_Type[10];   //10段路径各自的类型：直线/圆弧/
	float A[10]={0};                // 加速度数组
    float R[10];                // 半径数组
    float T[10]={0};                // 时间数组
    uint8_t num_module = 5;
//    static uint8_t P_Num = 0;
    
    if (P_Num == 0) 
	{
        Point_Start[0].fpX = p_nav->auto_path.pos_pid.x.fpFB;//立刻读取反馈作为x,y起始坐标
        Point_Start[0].fpY = p_nav->auto_path.pos_pid.y.fpFB;

//        Path_Permuta->Rotation_Start[0] = p_nav->auto_path.pos_pid.w.fpFB;//读取反馈作为角度起始值
    }
	
	// 设置路径参数
    // 1. y轴正方向匀加速
    V_Start[0].fpLength = 0.001;
    V_Start[0].fpThetha = 90;
    V_Start[0].type = POLAR;
    V_End[0].fpLength = 1000;
    V_End[0].fpThetha = 90;
    V_End[0].type = POLAR;
    Path_Type[0] = LINE;
    A[0] = 500;

    // 2. y轴正方向匀速
    Point_Inc[1].fpLength = 2000;
    Point_Inc[1].fpThetha = 90;
    Point_Inc[1].type = POLAR;
    Path_Type[1] = LINE;

    // 3. 左转圆弧
    V_End[2].fpLength = 1000;
    V_End[2].fpThetha = 0;
    R[2] = 1000;
    V_End[2].type = POLAR;
    Path_Type[2] = CIRCLE;

    // 4. 直线匀速
    Point_Inc[3].fpLength = 2000;
    Point_Inc[3].fpThetha = 0;
    Point_Inc[3].type = POLAR;
    Path_Type[3] = LINE;

    // 5. 直线减速
    V_End[4].fpLength = 0;
    V_End[4].fpThetha = 0;
    V_End[4].type = POLAR;
    A[4] = -500;
    Path_Type[4] = LINE;

    // 调用初始化函数
    Path_Permutation( Path_Permuta, Point_Start, Point_Inc, V_Start, V_End, Path_Type, A, R, T, num_module, P_Num);
}

/*******************************************************************************************
函数名称：Path_Permutation_Set_2
函数功能：设置路径规划的初始参数，包括起始位置、速度、加速度、路径类型等，并调用路径初始化函数完成规划。
输入：	  
    - PATH_PERMUTATION *Path_Permuta：路径规划数据结构指针，用于存储路径规划结果。
    - ST_Nav *p_nav：导航状态数据结构指针，用于获取当前位置和角度反馈值。
输出：	  
    - 初始化 PATH_PERMUTATION 结构的路径参数。
备注：
    - 该函数规划了 8 段路径，路径类型包括直线匀加速、匀速、匀减速，以及圆弧运动。
    - 路径段的参数根据任务需求手动设置，每段路径的类型和相关运动参数需在函数内定义。
    - 起始位置和起始角度从导航反馈数据中获取，确保路径规划的起点准确。
    - 调用 Path_Permutation 函数完成路径段的初始化和计算。
*******************************************************************************************/
void Path_Permutation_Set_2(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav)
{
	ST_VECTOR Point_Start[10]; //路程起始坐标
	ST_VECTOR Point_Inc[10]; //路程变化量
	ST_VECTOR V_Start[10];   //速度起始点
	ST_VECTOR V_End[10];     //速度终止点
	PATH_TYPE Path_Type[10];   //10段路径各自的类型：直线/圆弧/
	float A[10];                // 加速度数组
    float R[10];                // 半径数组
    float T[10];                // 时间数组
    uint8_t num_module = 8;
//    static uint8_t P_Num = 0;
    
    if (P_Num == 0) 
	{
        Point_Start[0].fpX = p_nav->auto_path.pos_pid.x.fpFB;//立刻读取反馈作为x,y起始坐标
        Point_Start[0].fpY = p_nav->auto_path.pos_pid.y.fpFB;

        Path_Permuta->Rotation_Start[0] = p_nav->auto_path.pos_pid.w.fpFB;//读取反馈作为角度起始值
    }

    // 设置路径参数
    // 1. 直线匀加速
    V_Start[0].fpLength = 0.001;
    V_Start[0].fpThetha = 0;
    V_Start[0].type = POLAR;
    V_End[0].fpLength = 2600;
    V_End[0].fpThetha = 15;
    V_End[0].type = POLAR;
    Path_Type[0] = LINE;
    A[0] = 1500;

    // 2. 斜线匀速
    Point_Inc[1].fpLength = 1600;
    Point_Inc[1].fpThetha = 15;
    Point_Inc[1].type = POLAR;
    Path_Type[1] = LINE;

    // 3. 圆弧
    V_End[2].fpLength = 2600;
    V_End[2].fpThetha = 90;
    R[2] = 2500;
    V_End[2].type = POLAR;
    Path_Type[2] = CIRCLE;

    // 4. 直线匀速
    Point_Inc[3].fpLength = 1000;
    Point_Inc[3].fpThetha = 90;
    Point_Inc[3].type = POLAR;
    Path_Type[3] = LINE;

    // 5. 直线减速
    V_End[4].fpLength = 1300;
    V_End[4].fpThetha = 90;
    V_End[4].type = POLAR;
    A[4] = -2300;
    Path_Type[4] = LINE;

    // 6. 圆弧
    V_End[5].fpLength = 1300;
    V_End[5].fpThetha = 180;
    R[5] = 1200;
    V_End[5].type = POLAR;
    Path_Type[5] = CIRCLE;

    // 7. 直线匀速
    Point_Inc[6].fpLength = 1000;
    Point_Inc[6].fpThetha = 180;
    Point_Inc[6].type = POLAR;
    Path_Type[6] = LINE;

    // 8. 直线减速
    V_End[7].fpLength = 0.001;
    V_End[7].fpThetha = 180;
    V_End[7].type = POLAR;
    A[7] = -2000;
    Path_Type[7] = LINE;

    // 调用初始化函数
    Path_Permutation( Path_Permuta, Point_Start, Point_Inc, V_Start, V_End, Path_Type, A, R, T, num_module, P_Num);
}
	
//测试路径2
void Path_Permutation_Set_3(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav)
{
	ST_VECTOR Point_Start[10]; //路程起始坐标
	ST_VECTOR Point_Inc[10]; //路程变化量
	ST_VECTOR V_Start[10];   //速度起始点
	ST_VECTOR V_End[10];     //速度终止点
	PATH_TYPE Path_Type[10];   //10段路径各自的类型：直线/圆弧/
	float A[10]={0};                // 加速度数组
    float R[10];                // 半径数组
    float T[10]={0};                // 时间数组
    uint8_t num_module = 9;
//    static uint8_t P_Num = 0;
    
    if (P_Num == 0) 
	{
        Point_Start[0].fpX = p_nav->auto_path.pos_pid.x.fpFB;//立刻读取反馈作为x,y起始坐标
        Point_Start[0].fpY = p_nav->auto_path.pos_pid.y.fpFB;

//        Path_Permuta->Rotation_Start[0] = p_nav->auto_path.pos_pid.w.fpFB;//读取反馈作为角度起始值
    }
	
	// 设置路径参数
    // 1. y轴正方向匀加速
    V_Start[0].fpLength = 0.001;
    V_Start[0].fpThetha = 90;
    V_Start[0].type = POLAR;
    V_End[0].fpLength = 1000;
    V_End[0].fpThetha = 90;
    V_End[0].type = POLAR;
    Path_Type[0] = LINE;
    A[0] = 500;

    // 2. y轴正方向匀速
    Point_Inc[1].fpLength = 2000;
    Point_Inc[1].fpThetha = 90;
    Point_Inc[1].type = POLAR;
    Path_Type[1] = LINE;

    // 3. 右转圆弧
    V_End[2].fpLength = 1000;
    V_End[2].fpThetha = 0;
    R[2] = 1000;
    V_End[2].type = POLAR;
    Path_Type[2] = CIRCLE;

    // 4. 直线匀速
    Point_Inc[3].fpLength = 2000;
    Point_Inc[3].fpThetha = 0;
    Point_Inc[3].type = POLAR;
    Path_Type[3] = LINE;

    // 5. 直线减速
    V_End[4].fpLength = 0;
    V_End[4].fpThetha = 0;
    V_End[4].type = POLAR;
    A[4] = -500;
    Path_Type[4] = LINE;
	
	// 6. y轴正方向匀加速
    V_End[5].fpLength = 1000;
    V_End[5].fpThetha = 90;
    V_End[5].type = POLAR;
    Path_Type[5] = LINE;
    A[5] = 500;
	
	// 7. y轴正方向匀速
    Point_Inc[6].fpLength = 2000;
    Point_Inc[6].fpThetha = 90;
    Point_Inc[6].type = POLAR;
    Path_Type[6] = LINE;

    // 8. 右转圆弧
    V_End[7].fpLength = 1000;
    V_End[7].fpThetha = 0;
    R[7] = 1000;
    V_End[7].type = POLAR;
    Path_Type[7] = CIRCLE;

    // 9. 直线匀速
    Point_Inc[8].fpLength = 2000;
    Point_Inc[8].fpThetha = 0;
    Point_Inc[8].type = POLAR;
    Path_Type[8] = LINE;

    // 调用初始化函数
    Path_Permutation( Path_Permuta, Point_Start, Point_Inc, V_Start, V_End, Path_Type, A, R, T, num_module, P_Num);
}
	
void Rotation_Permutation_Set_3(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav)
{
	float Rotation_Start[10],W_Start[10],Rotation_Inc[10],W_End[10];
	float A_W[10] = {0};
	float T_W[10] = {0};
	uint8_t num_module_w = 3;//路径段数
	
	if (W_Num == 0) 
	{
        Path_Permuta->Rotation_Start[0] = p_nav->auto_path.pos_pid.w.fpFB;//读取反馈作为角度起始值
    }
	
	//1.匀加速旋转
	W_Start[0] = 0.001;
	W_End[0] = 60;
	A_W[0] = 60;
	
	//2.匀速旋转
	Rotation_Inc[1] = 30;
	A_W[1] = 0;
	
	//3.匀减速旋转
	W_End[2] = 0.001;
	A_W[2] = -60;
	
	// 调用初始化函数
//    Rotation_Permutation( Path_Permuta,Rotation_Start, W_Start, Rotation_Inc, W_End);
	
}
/*******************************************************************************************
函数名称：Path_Permutation
函数功能：路径规划的初始化与计算，根据给定的起始位置、速度、加速度、路径类型等参数，计算每段路径的运动参数，包括位移增量、终止速度、时间等。
输入：	  
    - PATH_PERMUTATION *Path_Permuta：路径规划数据结构指针，用于存储计算结果。
    - ST_VECTOR* Point_Start：起始位置向量数组。
    - ST_VECTOR* Point_Inc：位置增量向量数组。
    - ST_VECTOR* V_Start：起始速度向量数组。
    - ST_VECTOR* V_End：终止速度向量数组。
    - PATH_TYPE* Path_Type：路径类型数组（直线、圆弧等）。
    - fp32* A：加速度数组。
    - fp32* R：圆弧半径数组。
    - fp32* T：时间数组。
    - uint8_t num_module：路径段总数。
    - uint8_t i：当前路径段索引。
输出：	  
    - 更新 PATH_PERMUTATION 结构中的相关字段，包括路径类型、位置增量、速度、时间等计算结果。
备注：
    - 支持直线和圆弧路径的规划，路径可以是匀速或匀加速运动。
    - 各位置和速度的坐标可在直角坐标系和极坐标系之间转换。
*******************************************************************************************/
void Path_Permutation( PATH_PERMUTATION *Path_Permuta, ST_VECTOR* Point_Start, ST_VECTOR* Point_Inc, 
                      ST_VECTOR* V_Start, ST_VECTOR* V_End, PATH_TYPE* Path_Type, fp32* A, fp32* R, fp32* T, 
                      uint8_t num_module, uint8_t i) 
{
    if (i == 0) 
	{
		//指定启动的速度和方向
        Path_Permuta->V_Start[0].fpLength = V_Start[0].fpLength;
        Path_Permuta->V_Start[0].fpThetha = V_Start[0].fpThetha;
		Path_Permuta->V_Start[0].type = V_Start[0].type;
        Covert_coordinate(&Path_Permuta->V_Start[0], POLAR);
        //指定启动位置坐标
        Path_Permuta->Point_Start[0].fpX = Point_Start[0].fpX;
        Path_Permuta->Point_Start[0].fpY = Point_Start[0].fpY;
        Path_Permuta->Point_Start[0].type = Point_Start[0].type;
        Covert_coordinate(&Path_Permuta->Point_Start[0], CARTESIAN);
		//给路径数量赋值
        Path_Permuta->num_module = num_module;
    }
	//小于最大路径数量
    if (i < num_module) 
	{
		
        Path_Permuta->Path_Type[i] = Path_Type[i];
		//将起始位置和速度转换为直角坐标
        Covert_coordinate(&Path_Permuta->Point_Start[i], CARTESIAN);
        Covert_coordinate(&Path_Permuta->V_Start[i], CARTESIAN);
		//直线运动
        if (Path_Type[i] == LINE) 
		{
			//加速度为0 即匀速运动
            if ( fabs(A[i]) < EPS) 
			{
				//位置增量赋值
				Path_Permuta->Point_Inc[i].fpLength = Point_Inc[i].fpLength;
                Path_Permuta->Point_Inc[i].fpThetha = Point_Inc[i].fpThetha;
                Path_Permuta->Point_Inc[i].type = Point_Inc[i].type;
				Covert_coordinate(&Path_Permuta->Point_Inc[i], CARTESIAN);//转换为直角坐标
				//终止速度赋值为起始速度
				Path_Permuta->V_End[i].fpX = Path_Permuta->V_Start[i].fpX;
				Path_Permuta->V_End[i].fpY = Path_Permuta->V_Start[i].fpY;
				Path_Permuta->V_End[i].type = CARTESIAN;
				Covert_coordinate(&Path_Permuta->V_End[i], CARTESIAN);//转换为极坐标
				//时间计算 T=位移增量/速度
				Path_Permuta->T[i] = Path_Permuta->Point_Inc[i].fpLength / Path_Permuta->V_Start[i].fpLength;
            }
			//加速度不为零 即匀加速或匀减速运动
			else 
			{
				//终止速度赋值为目标终止速度
				Path_Permuta->V_End[i].fpLength = V_End[i].fpLength;
				Path_Permuta->V_End[i].fpThetha = V_End[i].fpThetha;
				Path_Permuta->V_End[i].type = V_End[i].type;
				Covert_coordinate(&Path_Permuta->V_End[i], CARTESIAN);//转换为直角坐标
				//加速度不变
				Path_Permuta->A[i] = A[i];
				//时间计算 T=速度差/加速度
				Path_Permuta->T[i] = fabsf((Path_Permuta->V_End[i].fpLength - Path_Permuta->V_Start[i].fpLength) / Path_Permuta->A[i]);
				//位移增量计算 位移=(末速度平方-初速度平方)/2*加速度
				Path_Permuta->Point_Inc[i].fpLength = (Path_Permuta->V_End[i].fpLength 
					* Path_Permuta->V_End[i].fpLength - Path_Permuta->V_Start[i].fpLength 
					* Path_Permuta->V_Start[i].fpLength) / (2.f * Path_Permuta->A[i]);
				
				
                if (Path_Permuta->Point_Inc[i].fpLength >= 0)//位移增量为正
				{
					//位移增量与初速度同向
                    Path_Permuta->Point_Inc[i].fpThetha = Path_Permuta->V_Start[i].fpThetha;
                } 
				else //位移增量为负
				{
					//位移增量与初速度反向
                    Path_Permuta->Point_Inc[i].fpThetha = Path_Permuta->V_Start[i].fpThetha + 180.f;
                }
				
                Path_Permuta->Point_Inc[i].type = POLAR;
				//位移增量转换为直角坐标
                Covert_coordinate(&Path_Permuta->Point_Inc[i], CARTESIAN);
            }
        } 
		
		//匀速圆弧
		else if (Path_Type[i] == CIRCLE) 
		{
			//终止速度赋值为目标终止速度
            Path_Permuta->V_End[i].fpLength = V_End[i].fpLength;
            Path_Permuta->V_End[i].fpThetha = V_End[i].fpThetha;
            Path_Permuta->V_End[i].type = V_End[i].type;
            Covert_coordinate(&Path_Permuta->V_End[i], CARTESIAN);//转换为直角坐标
            //陀螺仪反馈角度逆时针为正 相当于终止速度和起始速度顺时针方向夹角在0°-180°之间
			if (Path_Permuta->V_End[i].fpThetha - Path_Permuta->V_Start[i].fpThetha > 0 
				&& Path_Permuta->V_End[i].fpThetha - Path_Permuta->V_Start[i].fpThetha <= 180) 
			{
				//左转
                Path_Permuta->R[i] = R[i];
            } 
			else if (Path_Permuta->V_End[i].fpThetha - Path_Permuta->V_Start[i].fpThetha > 180) 
			{
				//右转
                Path_Permuta->R[i] = -R[i];
            } 
			else if (Path_Permuta->V_End[i].fpThetha - Path_Permuta->V_Start[i].fpThetha < 0 
				&& Path_Permuta->V_End[i].fpThetha - Path_Permuta->V_Start[i].fpThetha >= -180) 
			{
				//左转
                Path_Permuta->R[i] = -R[i];
            } 
			else 
			{
				//右转
                Path_Permuta->R[i] = R[i];
            }
			//时间计算 弧长/速度
            Path_Permuta->T[i] = (Path_Permuta->V_End[i].fpThetha - Path_Permuta->V_Start[i].fpThetha) * RADIAN * Path_Permuta->R[i] / Path_Permuta->V_Start[i].fpLength;
            //x方向增量
			Path_Permuta->Point_Inc[i].fpX = Path_Permuta->R[i] * (sinf(Path_Permuta->V_End[i].fpThetha * RADIAN) 
				- sinf(Path_Permuta->V_Start[i].fpThetha * RADIAN));
			//y方向增量
            Path_Permuta->Point_Inc[i].fpY = Path_Permuta->R[i] * (cosf(Path_Permuta->V_Start[i].fpThetha * RADIAN) 
				- cosf(Path_Permuta->V_End[i].fpThetha * RADIAN));
			
            Path_Permuta->Point_Inc[i].type = CARTESIAN;
            Covert_coordinate(&Path_Permuta->Point_Inc[i], CARTESIAN);
        }
		
		//第i+1段的起始位置为第i段起始位置+增量
        Path_Permuta->Point_Start[i + 1].fpX = Path_Permuta->Point_Start[i].fpX + Path_Permuta->Point_Inc[i].fpX;
        Path_Permuta->Point_Start[i + 1].fpY = Path_Permuta->Point_Start[i].fpY + Path_Permuta->Point_Inc[i].fpY;
        //第i+1段的起始速度为第i段终止速度
		Path_Permuta->V_Start[i + 1].fpX = Path_Permuta->V_End[i].fpX;
        Path_Permuta->V_Start[i + 1].fpY = Path_Permuta->V_End[i].fpY;
    }
}

//void Rotation_Permutation(PATH_PERMUTATION *Path_Permuta,float* Rotation_Start,float* W_Start,float* Rotation_Inc,float* W_End,
//		float* A_W,float* T_W,uint8_t num_modele_w)
//{
//	
//	
//}
/*********************************************************************************************************
函数名称：void NavPosition(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta)
函数功能：计算组合路径的速度期望，位置期望
输入:     1.p_nav        输出自动路径的实时参数--在全局坐标系的速度、机器人当前状态、跑自动路径的一些参数number等
		  2.Path_Permuta 输入生成路径的基本参数--具体的规划速度加速度坐标等等
备注:生成位置和速度期望，无自转
**********************************************************************************************************/ 
void NavPosition(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta)
{
	fp32 alpha;
	t_run = Ts * p_nav->auto_path.run_time;  //t_run单位就是秒了
	
	//直线         
	if(Path_Permuta->Path_Type[P_Num] == LINE)
    {
		if(Path_Permuta->A[P_Num] == 0)//匀速直线
		{ //将路径拆分成一段一段的，之后用P_Num标志，每段结束有标志位这样来卡一下路径速度
			//目标位置 = 起始位置 + 速度 * 时间
			p_nav->auto_path.pos_pid.x.fpDes = Path_Permuta->Point_Start[P_Num].fpX +  Path_Permuta->V_Start[P_Num].fpX * t_run;
			p_nav->auto_path.pos_pid.y.fpDes = Path_Permuta->Point_Start[P_Num].fpY +  Path_Permuta->V_Start[P_Num].fpY * t_run;
			//目标速度 = 起始速度
			p_nav->auto_path.auto_path_vel.fpVx = Path_Permuta->V_Start[P_Num].fpX;
			p_nav->auto_path.auto_path_vel.fpVy = Path_Permuta->V_Start[P_Num].fpY;
		}
		else//加速直线
			{
				//x轴目标位置 = 起始位置 + 初速度*时间 + (x轴方向加速度 * t*t )/2
				p_nav->auto_path.pos_pid.x.fpDes = Path_Permuta->Point_Start[P_Num].fpX +  Path_Permuta->V_Start[P_Num].fpX * t_run + 
													 Path_Permuta->A[P_Num] * cosf(Path_Permuta->V_End[P_Num].fpThetha * RADIAN) * pow(t_run,2.f) / 2.f;
				//y轴目标位置 = 起始位置 + 初速度*时间 + (y轴方向加速度 * t*t )/2
				p_nav->auto_path.pos_pid.y.fpDes = Path_Permuta->Point_Start[P_Num].fpY +  Path_Permuta->V_Start[P_Num].fpY * t_run + 
													 Path_Permuta->A[P_Num] * sinf(Path_Permuta->V_End[P_Num].fpThetha * RADIAN) * pow(t_run,2.f) / 2.f;
				
				//x轴目标速度 = 初速度 + x轴方向加速度*t
				//y轴目标速度 = 初速度 + y轴方向加速度*t
				p_nav->auto_path.auto_path_vel.fpVx = Path_Permuta->V_Start[P_Num].fpX + Path_Permuta->A[P_Num] * t_run * cosf(Path_Permuta->V_End[P_Num].fpThetha * RADIAN);
				p_nav->auto_path.auto_path_vel.fpVy = Path_Permuta->V_Start[P_Num].fpY + Path_Permuta->A[P_Num] * t_run * sinf(Path_Permuta->V_End[P_Num].fpThetha * RADIAN);
			}
	}
	//匀速圆弧
	if(Path_Permuta->Path_Type[P_Num] == CIRCLE)
	{
		//初末夹角
		alpha = Path_Permuta->V_End[P_Num].fpThetha - Path_Permuta->V_Start[P_Num].fpThetha;
		//将夹角缩小在[-180,180]之间		
		if(alpha > 180  )
			alpha -=  360;
		if( alpha < -180)
			alpha +=  360;
		//x轴目标位置 = 起始位置 + 半径 * (sin当前角度 - sin初始角度)		
		p_nav->auto_path.pos_pid.x.fpDes = Path_Permuta->Point_Start[P_Num].fpX +  Path_Permuta->R[P_Num] * 
				                                (sinf((Path_Permuta->V_Start[P_Num].fpThetha + alpha  * t_run / Path_Permuta->T[P_Num])*RADIAN) - 
				                                 sinf(Path_Permuta->V_Start[P_Num].fpThetha*RADIAN));
		//y轴目标位置 = 起始位置 + 半径 * (cos当前角度 - cos初始角度)	
		p_nav->auto_path.pos_pid.y.fpDes = Path_Permuta->Point_Start[P_Num].fpY +  Path_Permuta->R[P_Num] * 
				                                    (cosf(Path_Permuta->V_Start[P_Num].fpThetha*RADIAN)- 
				                                     cosf((Path_Permuta->V_Start[P_Num].fpThetha + alpha * t_run / Path_Permuta->T[P_Num])*RADIAN));
		//目标速度 = 速度大小*对应方向
		p_nav->auto_path.auto_path_vel.fpVx = Path_Permuta->V_Start[P_Num].fpLength * 
				                                     cosf((Path_Permuta->V_Start[P_Num].fpThetha + alpha * t_run / Path_Permuta->T[P_Num])*RADIAN);
 		p_nav->auto_path.auto_path_vel.fpVy = Path_Permuta->V_Start[P_Num].fpLength * 
				                                     sinf((Path_Permuta->V_Start[P_Num].fpThetha + alpha * t_run / Path_Permuta->T[P_Num])*RADIAN);
	 }
	 if(Path_Permuta->Path_Type[P_Num] == BEZIER)
	 {
		
	 }
      
}


/*********************************************************************************************************
函数名称：void NavRotation(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta)
函数功能：设置组合路径的转速，角度期望
输入:     1.p_nav        输出自动路径的实时参数
		  2.Path_Permuta 输入生成路径的基本参数
备注:自转
**********************************************************************************************************/ 
void NavRotation(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta)
{
	//计算出旋转所需时间
	t_rotation = Ts * p_nav->auto_path.rotation_time;
	//旋转计数小于总的旋转次数
	if(W_Num < Path_Permuta->num_module_w)
	{
		//旋转时间小于当前路径所需时间
		if(t_rotation < Path_Permuta->T_W[W_Num] )
		{ 
			//当角加速度不为零时即加速/减速旋转
			if(fabs(Path_Permuta->A_W[W_Num] ) > EPS)
			{
				//角度目标值 = 角度起始值 + 初始角速度*时间 + 角加速度 * 时间 * 时间 /2
				p_nav->auto_path.pos_pid.w.fpDes =  Path_Permuta->Rotation_Start[W_Num] + Path_Permuta->W_Start[W_Num] * t_rotation + Path_Permuta->A_W[W_Num] * pow(t_rotation,2) / 2.f;
				p_nav->auto_path.auto_path_vel.fpW = Path_Permuta->W_Start[W_Num] + Path_Permuta->A_W[W_Num] * t_rotation;
				
			}
			else//匀速旋转
			{
				//角度目标值 = 角度起始值 + 角速度 * 时间
				p_nav->auto_path.pos_pid.w.fpDes =  Path_Permuta->Rotation_Start[W_Num] + Path_Permuta->W_Start[W_Num] * t_rotation;
				p_nav->auto_path.auto_path_vel.fpW = Path_Permuta->W_Start[W_Num];
			}
		}
		//旋转时间大于等于所需时间即完成该段路径
		else
		{
			W_Num++;//次数++
			p_nav->auto_path.rotation_time = 0;//时间归零
		}
	}
	//旋转计数等于路径总的旋转次数
	if(W_Num == Path_Permuta->num_module_w)
	{
		//角度目标值设置为最后一次的起始值
		p_nav->auto_path.pos_pid.w.fpDes = Path_Permuta->Rotation_Start[P_Num-1] + Path_Permuta->Rotation_Inc[P_Num-1] ;
  		//角速度设置为零
		p_nav->auto_path.auto_path_vel.fpW = 0;
	}
	
}


/*********************************************************************************************************
函数名称：void CheckPathEnd(cNav *p_nav,PATH_PERMUTATION *Path_Permuta)
函数功能：判断路径状态（是否结束），给标志位赋值
输入:     1.p_nav        输出自动路径的实时参数
					2.Path_Permuta 输入生成路径的基本参数
备注:
**********************************************************************************************************/ 
void CheckPathEnd(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta)
{
	//对P_num进行递增遍历 执行写好的路径
	if(P_Num < Path_Permuta->num_module && t_run >= Path_Permuta->T[P_Num])
	{
		P_Num++;//切到下一个路径
		flag_permutation_path = 1;//组合路径参数初始化
		p_nav->auto_path.run_time = 0;//运行时间重置为零
	}
	//直至P_num和总路径数相等
	else if(P_Num == Path_Permuta->num_module)
	{
		if(t_run < 0.1f)//极短时间内 相当于进行一个锁死
		{
			//将目标位置和速度设置为最后一段路径的参数
			p_nav->auto_path.pos_pid.x.fpDes = Path_Permuta->Point_Start[P_Num - 1].fpX +  Path_Permuta->Point_Inc[P_Num - 1].fpX;
			p_nav->auto_path.pos_pid.y.fpDes = Path_Permuta->Point_Start[P_Num - 1].fpY +  Path_Permuta->Point_Inc[P_Num - 1].fpY;
			p_nav->auto_path.auto_path_vel.fpVx = 0;
			p_nav->auto_path.auto_path_vel.fpVy = 0;
		}
		else
		{
			P_Num = 0;//重置为零
			W_Num = 0;
			p_nav->auto_path.run_time = 0;
			p_nav->auto_path.rotation_time = 0;
			p_nav->nav_state = NAV_STOP;
			
		}
	}

}
/*******************************************************************************************
函数名称：Covert_coordinate
函数功能：在直角坐标系（CARTESIAN）和极坐标系（POLAR）之间转换坐标，并更新坐标类型。
输入：	  
    - ST_VECTOR *a：待转换的坐标向量指针，包含坐标值及当前坐标类型。
    - COORDINATE _type：目标坐标类型，CARTESIAN（直角坐标系）或 POLAR（极坐标系）。
输出：	  
    - 修改输入的 ST_VECTOR 结构体内容，将坐标转换为指定的目标坐标系。
备注：
    - 当当前坐标类型为 POLAR 时，将极坐标（长度和角度）转换为直角坐标（x 和 y）。
    - 当当前坐标类型为 CARTESIAN 时，将直角坐标（x 和 y）转换为极坐标（长度和角度）。
    - 角度单位为度，内部计算需转换为弧度。
    - 对特殊情况（x 和 y 均接近 0）处理时，角度默认设置为 0。
*******************************************************************************************/
void Covert_coordinate(ST_VECTOR *a,COORDINATE _type)
{
    if(a->type == POLAR)
    {
    a->fpX = a->fpLength*cosf(a->fpThetha*RADIAN);
    a->fpY = a->fpLength*sinf(a->fpThetha*RADIAN);
    }
    else if(a->type == CARTESIAN)
    {
        a->fpLength = sqrt(pow(a->fpX, 2) + pow(a->fpY, 2));
        if(fabs(a->fpY)<EPS&&fabs(a->fpX)<EPS)
        {
                a->fpThetha = 0;
        }
        else
        a->fpThetha = atan2(a->fpY,a->fpX)/RADIAN;
    }
    a->type = _type;
}



void path_choose(ST_Nav *p_nav)//通过SET_NAV_PATH_AUTO(number)来设置auto_path.number，选择使用哪个打点路径，最后用遥控器来控制Number
{
	switch (p_nav->auto_path.number)
	{
	case 0:
		break;
	case 1:
		Path_Calibration(&st_nav,&stChassis_run);
		break;
	case 2:
		path_rotation(&st_nav);
	default:
		break;
	}
}

static void Path_Calibration(ST_Nav *p_nav,ST_Chassis_Run *pstChassis_run)//一段任意方向，任意大小的直线，同时改变朝向，用于执行动作前的校准
{
//  static fp32 DELTA_X, DELTA_Y;
	static fp32 Vmax,Amax,W;
	static fp32 alpha;
  if (flag_record) //初始化加速度，运动时间，位移etc
	{
		StartX = p_nav->auto_path.pos_pid.x.fpFB;
		StartY = p_nav->auto_path.pos_pid.y.fpFB;
		StartQ = p_nav->auto_path.pos_pid.w.fpFB;
		
		p_nav->auto_path.pos_pid.x.fpUi = 0;
		p_nav->auto_path.pos_pid.y.fpUi = 0;
		p_nav->auto_path.pos_pid.w.fpUi = 0;
		
		DELTA_X = point_end.x - StartX;
		DELTA_Y = point_end.y - StartY;
		DELTA_Q = point_end.q - StartQ;
		while(fabs(DELTA_Q) >= 180)
		{
		  if(DELTA_Q >= 0)
			{
			  DELTA_Q -= 360;
			}
			else
			{
			  DELTA_Q += 360;
			}
		}
		
		Vmax = 2000;
		Amax = 1500;
		
		alpha = atan2f(DELTA_Y, DELTA_X);
		if(Geometric_mean(DELTA_X, DELTA_Y)-pow(Vmax,2)/Amax > 0)
		{
		  t1 = Vmax / Amax;
		  t2 = (Geometric_mean(DELTA_X, DELTA_Y)-t1*t1*Amax) / Vmax;
		  t3 = t1;
		}
		else
		{
		  t1 = sqrt(Geometric_mean(DELTA_X, DELTA_Y)/ Amax);
		  t2 = 0;
		  t3 = t1;
		}
		W = DELTA_Q / (0.8f * (t1 + t2 + t3));
		
		flag_record = 0;
	}
	t_run = Ts * p_nav->auto_path.run_time;
//	if (t_run < 0.8f * (t1 + t2 + t3))
//	{
//    p_nav->auto_path.pos_pid.w.fpDes = StartQ + W * t_run;
//    p_nav->auto_path.auto_path_vel.fpW = W;
//  } else if (t_run < t1 + t2 + t3 + 0.1f) {
//    p_nav->auto_path.pos_pid.w.fpDes = StartQ + DELTA_Q;
//    p_nav->auto_path.auto_path_vel.fpW = 0;
//  } else {
//    p_nav->auto_path.pos_pid.w.fpSumE = 0;
//  }
	
	if (t_run < t1)
	{
	  p_nav->auto_path.pos_pid.x.fpDes = StartX + Amax*cos(alpha)*pow(t_run,2)/2.f;
		p_nav->auto_path.pos_pid.y.fpDes = StartY + Amax*sin(alpha)*pow(t_run,2)/2.f;
		p_nav->auto_path.auto_path_vel.fpVx = Amax*cos(alpha)*t_run;
 		p_nav->auto_path.auto_path_vel.fpVy = Amax*sin(alpha)*t_run;
	}
	else if (t_run < t1 + t2)
	{
	  p_nav->auto_path.pos_pid.x.fpDes = StartX + Amax*cos(alpha)*pow(t1,2)/2 + Vmax*cos(alpha)*(t_run-t1);
		p_nav->auto_path.pos_pid.y.fpDes = StartY + Amax*sin(alpha)*pow(t1,2)/2 + Vmax*sin(alpha)*(t_run-t1);
		p_nav->auto_path.auto_path_vel.fpVx = Vmax*cos(alpha);
 		p_nav->auto_path.auto_path_vel.fpVy = Vmax*sin(alpha);
	}
//	else if (t_run < t1 + t2 + t3 - time_delay)
//	{
//	  p_nav->auto_path.pos_pid.x.fpDes = StartX + DELTA_X - Amax*cos(alpha)*pow(t1 + t2 + t3 - t_run,2)/2.f;
//		p_nav->auto_path.pos_pid.y.fpDes = StartY + DELTA_Y - Amax*sin(alpha)*pow(t1 + t2 + t3 - t_run,2)/2.f;
//		p_nav->auto_path.auto_path_vel.fpVx = Amax*cos(alpha)*(t1 + t2 + t3 - t_run);
// 		p_nav->auto_path.auto_path_vel.fpVy = Amax*sin(alpha)*(t1 + t2 + t3 - t_run);
//	}
	else if (t_run < t1 + t2 + t3)
	{
		p_nav->auto_path.pos_pid.x.fpDes = StartX + DELTA_X - Amax*cos(alpha)*pow(t1 + t2 + t3 - t_run,2)/2.f;
		p_nav->auto_path.pos_pid.y.fpDes = StartY + DELTA_Y - Amax*sin(alpha)*pow(t1 + t2 + t3 - t_run,2)/2.f;
		p_nav->auto_path.auto_path_vel.fpVx = Amax*cos(alpha)*(t1 + t2 + t3 - t_run);
 		p_nav->auto_path.auto_path_vel.fpVy = Amax*sin(alpha)*(t1 + t2 + t3 - t_run);
	}
	else if(t_run < t1 + t2 + t3 + 0.4f)
	{
		p_nav->auto_path.pos_pid.x.fpDes = StartX + DELTA_X;
		p_nav->auto_path.pos_pid.y.fpDes = StartY + DELTA_Y;
		p_nav->auto_path.auto_path_vel.fpVx = 0;
 		p_nav->auto_path.auto_path_vel.fpVy = 0;
	}
	else
	{
		p_nav->auto_path.run_time = 0;
		p_nav->nav_state = NAV_LOCK;	

		flag_lock  = 1;

		p_nav->auto_path.pos_pid.x.fpUi = 0;
		p_nav->auto_path.pos_pid.y.fpUi = 0;
		p_nav->auto_path.pos_pid.w.fpUi = 0;
		
		
		path_state = PATH_END;       
	}
	
}
//任意角度的一段自转过程
static void path_rotation(ST_Nav *p_nav)
{
	
	static fp32 t1 , t2 , t3;
	static fp32 A_W_up;
	static fp32 A_W_down;
	static fp32 Alpha,W;

	if (flag_record) 
	{
		A_W_up = 90;
		A_W_down = 90;
		W = 90;
		StartX = p_nav->auto_path.pos_pid.x.fpFB;
		StartY = p_nav->auto_path.pos_pid.y.fpFB;
		StartQ = p_nav->auto_path.pos_pid.w.fpFB;
		Alpha = point_end.q - StartQ;
		while(fabs(Alpha) >= 180)
		{
		  if(Alpha >= 0)
			{
			  Alpha -= 360;
			}
			else
			{
			  Alpha += 360;
			}
		}
		if(Alpha >= 0)
		{
		  A_W_up = 90;
		  A_W_down = 90;
		  W = 45;
		}
		else
		{
		  A_W_up = -90;
		  A_W_down = -90;
		  W = -45;
		}
		
		if(fabs(Alpha) <= fabs(pow(W,2)/(A_W_up * 2.f) + pow(W,2)/(A_W_down * 2.f)))//总角度小于匀加和匀减过程转过的角度
		{ 
			t1 = sqrt(Alpha / A_W_up);
		  t2 = 0;
		  t3 = sqrt(Alpha / A_W_down);
    }else
		{
		  t1 = W / A_W_up;
		  t2 = (Alpha - A_W_up*pow(t1,2)) / W;
		  t3 = W / A_W_down ;
		}
		
		p_nav->auto_path.pos_pid.x.fpUi = 0;
		p_nav->auto_path.pos_pid.y.fpUi = 0;
		p_nav->auto_path.pos_pid.w.fpUi = 0;
		flag_record = 0;
	}

	t_run = Ts * p_nav->auto_path.run_time;
	
	if (t_run < t1 )
	{
		
		p_nav->auto_path.pos_pid.x.fpDes = StartX ;
		p_nav->auto_path.pos_pid.y.fpDes = StartY ;
		p_nav->auto_path.auto_path_vel.fpVx = 0;
 		p_nav->auto_path.auto_path_vel.fpVy = 0;
		p_nav->auto_path.pos_pid.w.fpDes = StartQ + A_W_up * pow(t_run,2) / 2.f;
		p_nav->auto_path.auto_path_vel.fpW  = W * t_run / t1;
	}
	else if (t_run < t1 + t2 )
	{
		p_nav->auto_path.pos_pid.x.fpDes = StartX;
		p_nav->auto_path.pos_pid.y.fpDes = StartY;
		p_nav->auto_path.auto_path_vel.fpVx = 0;
 		p_nav->auto_path.auto_path_vel.fpVy = 0 ;
		p_nav->auto_path.pos_pid.w.fpDes = StartQ + A_W_up * pow(t1,2) / 2.f + W * (t_run - t1);
		p_nav->auto_path.auto_path_vel.fpW  = W ;
	}
	else if (t_run < t1 + t2 + t3 )
  {
		p_nav->auto_path.pos_pid.x.fpDes = StartX;
		p_nav->auto_path.pos_pid.y.fpDes = StartY;
		p_nav->auto_path.auto_path_vel.fpVx = 0;
 		p_nav->auto_path.auto_path_vel.fpVy = 0 ;
		p_nav->auto_path.pos_pid.w.fpDes = StartQ + Alpha - A_W_up * pow(t1 + t2 + t3 - t_run,2) / 2.f ;
		p_nav->auto_path.auto_path_vel.fpW  = W * (t1 + t2 + t3 - t_run) / t3 ;
	}
	else if (t_run < t1 + t2 + t3 +0.1f)
	{
		p_nav->auto_path.pos_pid.x.fpDes = StartX;
		p_nav->auto_path.pos_pid.y.fpDes = StartY;
		p_nav->auto_path.auto_path_vel.fpVx = 0;
 		p_nav->auto_path.auto_path_vel.fpVy = 0;
		p_nav->auto_path.pos_pid.w.fpDes = StartQ + Alpha;
		p_nav->auto_path.auto_path_vel.fpW = 0 ;
	}
	else 
	{
		p_nav->auto_path.run_time = 0;
		p_nav->nav_state = NAV_LOCK;
		flag_lock  = 1;

		p_nav->auto_path.pos_pid.x.fpUi = 0;
		p_nav->auto_path.pos_pid.y.fpUi = 0;
		p_nav->auto_path.pos_pid.w.fpUi = 0;
		
		path_state = PATH_END;       
	}

}



