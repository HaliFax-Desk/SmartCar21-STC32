#include "Fuzzy.h"
#include "camer.h"
#include "motor.h"
#include "INIT.h"
#include "steer.h"
extern PID_Datatypedef SteerPIDdata;    //舵机的PID参数
#define H_Min   2
void Data_Settings(void)           //结构体赋值
{
  //图像参数
  
  ImageStatus.MiddleLine = 39;//中线
  ImageStatus.Det_all_k = 0.7;  //待定自动补线斜率
  ImageStatus.CirquePass = 'F';
  ImageStatus.IsCinqueOutIn = 'F';
  ImageStatus.CirqueOut = 'F';
  ImageStatus.CirqueOff = 'F';
  ImageStatus.straight_acc = 0;

  ImageStatus.TowPoint =24;           //前瞻  ///
  ImageStatus.Threshold_static = 70;   //静态阈值  40-80
  ImageStatus.Threshold_detach = 170;  //阳光算法  亮斑分离140-220
  ImageStatus.variance_acc = 21;       //直道检测
  SystemData.clrcle_num=0;
//  ImageStatus.newblue_flag=0;
//  SystemData.Stop = 1;                 //启动标志位

  /**位置式pid参数**/
//  SteerPIDdata.P = 5;
//  SteerPIDdata.I = 0.0;
//  SteerPIDdata.D = 8;

}