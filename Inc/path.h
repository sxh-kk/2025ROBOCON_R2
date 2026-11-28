#ifndef PATH_H
#define PATH_H

#include "ROBOT.h"


#define SPEED_PATH 1.0f

void SET_NAV_PATH_PERMUTATION(uint8_t number);

void path_permutation_choose(ST_Nav *p_nav);
//void Path_Permutation_Set_1(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav);
//void Path_Permutation_Set_2(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav);
//void Path_Permutation_Set_3(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav);

void Path_Permutation(ST_VECTOR* Point_Start, ST_VECTOR* Point_Inc, ST_VECTOR* V_Start, ST_VECTOR* V_End,
		                        PATH_TYPE* Path_Type, fp32* A, fp32* R, fp32* T, uint8_t num_module);
void Covert_coordinate(ST_VECTOR *a);
void NavRotation(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta);
void CheckPathEnd(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta);
void NavPosition(ST_Nav *p_nav,PATH_PERMUTATION *Path_Permuta);
static void Path_Calibration(ST_Nav *p_nav,ST_Chassis_Run *pstChassis_run);
void path_choose(ST_Nav *p_nav);
void SET_NAV_PATH_AUTO(uint8_t number);
void SET_NAV_PATH_VISION(uint8_t number);
void SET_NAV_AUTO_SPEED(void);
static void path_rotation(ST_Nav *p_nav);
void Auto_Path(PathSegment path[], uint8_t num_segments) ;
//void Path_Permutation_Set_Dribble(PATH_PERMUTATION *Path_Permuta,ST_Nav *p_nav);
#endif

