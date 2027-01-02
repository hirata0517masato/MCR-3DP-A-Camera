//**************************************************************************
// ﾌｧｲﾙ内容     「rmc_r4m1_advnaced_ver1」モータドライブ基板Advanced・アナログセンサ基板TypeS プログラム
// Copyright    ジャパンマイコンカーラリー実行委員会
// ライセンス   This software is released under the MIT License.
//              http://opensource.org/licenses/mit-license.php
//**************************************************************************

//======================================
// インクルード
//======================================
#include <SPI.h>                        // microSDとSPI通信するためのライブラリ
#include <SD.h>                         // microSD読み書きライブラリ
#include <EEPROM.h>                     // EEP-ROM(データフラッシュメモリ)読み書き
#include "FspTimer.h"                   // fsp_timerを使用するためのライブラリ
#include "mcr_gpt_lib.h"                // GPTを使用するためのライブラリ
#include "mcr_sw_lib.h"                 // スイッチのキーリピートなどを使用するためのライブラリ
#include "mcr_ad_lib.h"                 // A/D変換を使用するためのライブラリ
#include "mcr_sp_lib.h"                 // 圧電スピーカーを使用するためのライブラリ
//#include <MGLCD.h>                      // 出典；しなぷすのハード製作記　https://synapse.kyoto/lib/MGLCD/page001.html

//======================================
// シンボル定義
//======================================
const char *C_DATE = __DATE__;          // microSDのファイル日付用 コンパイルした日付
const char *C_TIME = __TIME__;          //                         コンパイルした時間

//#define DEBUG_PRINT //printfするとき有効化する

// ログ処理関係
#define LOG_MAX       (100)             // LOG_MAX × 10ms分のログをRAMに貯める ログが飛ぶときは増やしてください ただし、メモリの上限を超えるとエラーになります
#define LOG_NON       (0)               // ログの状態 何もしない
#define LOG_INIT      (1)               //            初期化
#define LOG_INIT_END  (2)               //            初期化
#define LOG_WRITE     (3)               //            書き込み
#define LOG_END       (4)               //            書き込み終了

#define MOTOR_CYCLE   47999             // 1ms/{1/(HOCO/1)} = 0.001 /{1/(48e6/1)} = 48000
#define FREE          1                 // モータモード　フリー
#define BRAKE         0                 // モータモード　ブレーキ

#define NN 2                            // 音階をNNターブ上げる
#define DO (523*NN)
#define RE (587*NN)
#define MI (659*NN)
#define FA (698*NN)
#define SO (784*NN)
#define RA (880*NN)
#define SHI (988*NN)
#define DO2 (1047*NN)

/* TSL1401CL */
#define	TSL1401_SI_HIGH	  R_PORT3->PODR_b.PODR4 = 1	/* D8 */
#define	TSL1401_SI_LOW	  R_PORT3->PODR_b.PODR4 = 0	/* D8 */
#define	TSL1401_CLK_HIGH	R_PORT3->PODR_b.PODR3 = 1	/* D9 */
#define	TSL1401_CLK_LOW	  R_PORT3->PODR_b.PODR3 = 0	/* D9 */


#define 	TSL1401_LineStart 	40		/* カメラで見る範囲(通常モード) */
#define 	TSL1401_LineStop  	87
#define 	TSL1401_LineStartSaka 	50		/* カメラで見る範囲(坂モード) */
#define 	TSL1401_LineStopSaka  	77
#define 	TSL1401_LineStartNonR 	40		/* カメラで見る範囲(右無視) */
#define 	TSL1401_LineStopNonR  	60
#define 	TSL1401_LineStartNonL 	68		/* カメラで見る範囲(左無視) */
#define 	TSL1401_LineStopNonL  	87

#define 	TSL1401_TARGET        750 //明るさの最大値の目標値


//======================================
// プロトタイプ宣言
//======================================
void AGTCallback(timer_callback_args_t __attribute((unused)) * p_args);
void GPTCallback(timer_callback_args_t __attribute((unused)) * p_args);
void GPT3Callback(timer_callback_args_t __attribute((unused)) * p_args);
unsigned char sensor_inp( void );
unsigned char center_inp( void );
unsigned char startbar_get( void );
unsigned char dipsw_get( void );
unsigned char pushsw_get( void );
unsigned char get_cn4( void );
void led_out( unsigned char led );
void led_out_m( unsigned char led );
void motor_r( int accele_l, int accele_r );
void motor_f( int accele_l, int accele_r );
void motor_mode_r( int mode_l, int mode_r );
void motor_mode_f( int mode_l, int mode_r );
void motor_st( int pwm );
int check_crossline( void );
int check_rightline( void );
int check_leftline_forC( void );
int check_rightline_forC( void );
int check_leftline( void );
int getServoAngle( void );
int getSakaAngle( void );
void servoControl( void );
void servoControl2( void );
int diff( int pwm );

unsigned long convertBCD_CharToLong( unsigned char hex );
void set_microSD_dateTime( uint16_t* date, uint16_t* time );

void tsl1401(void);
void expose( void );
void ImageCapture(int,int);
void binarization(int,int);
void WhiteLineWide(int,int);

//======================================
// グローバル変数の宣言
//======================================
FspTimer fsp_timer;                     // 割り込み関係
FspTimer gpt_timer;
FspTimer gpt3_timer;
mcr_ad ad;                              // A/D変換用
mcr_sp sp;                              // 圧電スピーカー用
mcr_sw sw4,sw3,sw2,sw1, sw0;            // スイッチSW4～SW0用

volatile int pattern = 0;                   // マイコンカー動作パターン
volatile unsigned long cnt_start = 0;       // スタートしてから1msごとに＋１
volatile unsigned long cnt1 = 0;            // タイマ用
volatile unsigned long cnt_check_sen = 0;   // タイマ用
volatile unsigned long cnt_check_enc = 0;   // タイマ用
volatile int f_setup_end = 0;               // setupが終了したら1になる
volatile int angle0_ad = 0;                 // 0度のときのgetServoAngle A/D値

volatile unsigned long   ul_cnt_straight_time_1ms = 0;/* 直線とカーブのカウント用   */
volatile unsigned long   ul_cnt_curve_time_1ms = 0;   // カーブ加速用のカウント用

volatile int saka_cnt = 0; //坂の回数

//char _buf[128];                         // LCD文字列作業用
char _fn_buf[16];                       // ファイルネーム文字列作業用
char _log_buf[130];                       // ログ文字列作業用

// エンコーダ関連
volatile long enc_total;                // 積算値(距離)保存用
volatile long enc_kizyun;               // 基準
volatile int enc;                       // 10ms毎の最新値

//  ステアリングモータ関連
volatile int pwm_trace;                 // 中心線トレーズ時のmotor_st PWM値
volatile int pwm_trace_IR;              // 中心線トレーズ時のmotor_st PWM値 赤外線センサー用
volatile int pwm_kakudo;                // 角度制御のときのmotor_st PWM値
volatile int set_angle;                 // 指示角度

volatile int fmotor,rmotor;

volatile char	Cu_flag = 0;			//0 = 直線, 1 = カーブ

// 坂道検出用
volatile unsigned long cnt_up;          // 上り坂 しきい値以上の連続時間

// IR
volatile int IR_L,IR_R,IR_sa; //赤外線センサー
volatile int IR_max[2] = {0};
volatile int IR_min[2] = {99999,99999};
volatile int IR_saka_flag = 0;
volatile int IR_calib_flag = 0;

//TSL1401割り込み処理用
volatile int ImageData[130];			      // カメラの値			
volatile int BinarizationData[130];	    // ２値化	
volatile int tsl1401_Max = 0,tsl1401_Max2 = 0,tsl1401_Min,tsl1401_Min2,tsl1401_Ave;	//カメラ読み取り最大値、最小値、平均値
volatile int tsl1401_WB_ave = 0;
volatile unsigned int 	tsl1401_Rsensor;				/* ラインの右端 */
volatile unsigned int 	tsl1401_Lsensor;				/* ラインの左端 */
volatile unsigned int 	tsl1401_Wide = 0;				/* ラインの幅 */
volatile int		        tsl1401_Center = 0;				/* ラインの重心 */
volatile int		        tsl1401_Center_lasttime = 64;		/* 前回のラインの重心 */
volatile int		        tsl1401_Center64 = 0;				/* ラインの重心 */
volatile int            tsl1401_White;					/* 白の数	*/
volatile int		        i_Center_offset = 0;
volatile int		        tsl1401_EXtime = 1500;//us単位　初期値

//カメラ 走行制御時に使用する用
volatile int		        camera_mode;				/* 0 = 通常 1 = 坂 2 = 右無視 3 = 左無視	*/
volatile int            camera_Max,camera_Min,camera_Ave;//明るさの最大値、最小値、平均値
volatile unsigned int 	Wide = 0;				/* ラインの幅 */
volatile unsigned int 	Wide_old = 0;				/* ラインの幅 */
volatile int		        Center = 0;				/* ラインの重心 */



// 内輪差値計算用　各マイコンカーに合わせて再計算して下さい
const int revolution_difference[] = {   // 角度から内輪、外輪回転差計算
    100, 98, 97, 95, 94,
    92, 91, 89, 88, 87,
    85, 84, 82, 81, 80,
    78, 77, 75, 74, 73,
    71, 70, 69, 68, 66,
    65, 64, 62, 61, 60,
    58, 57, 56, 54, 53,
    52, 50, 49, 47, 46,
    45, 43, 42, 40, 39,
    37
};

// microSD関連変数
ArduinoSPI SPI(MISO1, MOSI1, SCK1, FORCE_SPI1_MODE); // RMC-RA4M1のmicroSD用SPIを選択(SPIの各端子はpins_arduino.hで定義)
File microSD;                           // microSDのファイルアクセス用
int f_err_sd;                           // 1:mciroSDエラー 0:エラーなし
int log_pattern;                        // ログパターン
int log_st;                             // ログの状態
int log_write;                          // 構造体への書き込み位置
int log_read;                           // 構造体からの読み込み位置
typedef struct {
    uint16_t time;                      // 時間
    uint16_t ptn;                       // パターン
    int16_t Center;             // カメラセンター値
    int16_t Wide;               // カメラ ライン幅値
    int16_t angle;                      // 角度
    int16_t encoder;                    // エンコーダ
    char lf;                            // モータ左前
    char rf;                            // モータ右前
    char lr;                            // モータ左後
    char rr;                            // モータ右後
    char st;                            // モータステアリング
    int16_t saka_ad;                    // 坂AD
    int16_t IR_sa;                      // 赤外線センサー
    int16_t IR_saka_flag;               // 赤外線使用有無
    int16_t camera_mode;               // カメラモード
    int16_t camera_Max;               // カメラ最大値
    int16_t camera_Min;               // カメラ最小値
    int16_t camera_Ave;                // カメラ平均値
    int16_t tsl1401_WB_ave;             // カメラ全白、前黒の閾値
    int16_t tsl1401_EXtime;           //カメラ露光時間
    int16_t vbat;                       // バッテリー電圧
} log_t;
log_t log_buff[LOG_MAX];                // ログ保存用構造体
log_t log_raw;                          // ログ現在の値


// 液晶関係
//MGLCD_AQM1248A_SoftwareSPI MGLCD(MGLCD_SpiPin4( 12, 11, 10, 9),0); // (SCK,MOSI,CS,DI),Wait
//volatile unsigned long cnt_lcd;         // LCD処理で使用
//volatile int f_lcd;                     // 1msごとに1になる

// 各種センサ
volatile int ang;                       // 角度
volatile int ang_old;                       // 角度
volatile int saka;                      // 坂センサ（アナログ）
volatile char f_saka_up;                // 坂アップフラグ 1:UP
volatile char f_saka_down;              // 坂アップフラグ 1:DOWN
volatile float vbat;                    // 電圧

//コース記録関連
volatile int run_mode = 0; //0:記憶無し 1:1コーススタート 2:2コーススタート
volatile int c_cnt = 0; //クランク通過時にカウントアップ

//--------------------------------------------------------------------------------------
//パラメータ
/* 最大走行時間 (0.01秒)  1200 = 12s   */
#define 	MAXTIME 			1200 //1100	 

volatile uint16_t df_debug = 0;             // デバッグモード

volatile float df_p = 7.00;                    // PD制御のP値
volatile float df_d = 0.500;                    // PD制御のD値

volatile float df_p_IR = 7.00;                 // PD制御のP値 赤外線センサー用
volatile float df_d_IR = 0.500;                // PD制御のD値 赤外線センサー用

//----------------------------------------------------
volatile int  		i_Center_offset_MAX = 2;		/*カーブ時カメラセンターを移動＝寄せる 最小値 0 	*/
volatile int  		i_Center_offset_Angle = 1000;	/*この値につき１ＩＮ側に寄せる	正：OUT　負：IN		*/


volatile int		    i_TOPSPEED	=		50;		//直線

#define		MOTOR_OUT_BASE			100		//カーブ用　外側モーター用パラメーター

//前半
volatile int			i_SPEED_DOWN	=		250;//5		//角度によりi_TOPSPEEDを減速 カーブ前半 8 6
volatile int			i_MOTOR_out_R	=	 	100;//1		//外側モーター用パラメーター 1	-2
volatile int			i_MOTOR_in_F	=		300;//4		//内側モーター用パラメーター 	2 	1
volatile int			i_MOTOR_in_R	=		100;//-2		//内側モーター用パラメーター -2	-3

//後半
#define		Cu_N_time			200	//Cu_N_time ms カーブを走行すると後半になる 

volatile int			i_SPEED_DOWN_N=		400;//7		//角度によりi_TOPSPEEDを減速  カーブ後半 11 10
volatile int			i_MOTOR_out_R_N=	300;//5		//外側モーター用パラメーター 後半	5	5
volatile int			i_MOTOR_in_F_N=		500;//8		//内側モーター用パラメーター　後半	6	6
volatile int			i_MOTOR_in_R_N=		300;//6		//内側モーター用パラメーター　後半	3	3

#define		Cu_FREE_time  		15		//カーブ終了時の後輪フリーの時間(msec）

#define		Cu_BRAKE_time  		10		//カーブ進入時のブレーキ時間 (msec)
#define		Cu_BRAKE_SP 		30		//カーブ進入時にこの速度以上ならブレーキ
#define		Cu_BRAKE			-100		//カーブ進入時のブレーキ（後輪） 
#define		Cu_BRAKE_out		 -15		//カーブ進入時のブレーキ(前輪OUT） 
#define		Cu_BRAKE_Fin		-55		//カーブ進入時のブレーキ(前輪IN） 

//-------------------------------------------------------------
//坂
volatile int saka_max = 1; //認識できる坂の数

#define 	Saka_Encoder1  	800	//上り坂
#define 	Saka_Encoder2  	800	//坂頂上付近
#define 	Saka_Encoder3  	3000//坂上
#define 	Saka_Encoder3_2 3000//坂上(2回目)
#define		Saka_Encoder4  	1200//下り坂

volatile int		    i_TOPSPEED_saka	  =		30;		//上り坂
volatile int		    i_TOPSPEED_saka2	=		30;		//坂頂上付近
volatile int		    i_TOPSPEED_saka3	=		50;		//坂上
volatile int		    i_TOPSPEED_saka4	=		50;		//下り坂


//前半(坂上)
volatile int			i_SPEED_DOWN_saka	=		200;//5		//角度によりi_TOPSPEEDを減速 カーブ前半 8 6
volatile int			i_MOTOR_out_R_saka=	 	100;//1		//外側モーター用パラメーター 1	-2
volatile int			i_MOTOR_in_F_saka	=		300;//4		//内側モーター用パラメーター 	2 	1
volatile int			i_MOTOR_in_R_saka	=		100;//-2		//内側モーター用パラメーター -2	-3
//後半(坂上)
volatile int			i_SPEED_DOWN_N_saka=		300;//7		//角度によりi_TOPSPEEDを減速  カーブ後半 11 10
volatile int			i_MOTOR_out_R_N_saka=	  200;//5		//外側モーター用パラメーター 後半	5	5
volatile int			i_MOTOR_in_F_N_saka=		400;//8		//内側モーター用パラメーター　後半	6	6
volatile int			i_MOTOR_in_R_N_saka=		200;//6		//内側モーター用パラメーター　後半	3	3

//-------------------------------------------------------------
//クランク、ハーフ直後の設定値	カーブのパラメータ変更がクランク、ハーフに影響しないようにするため
#define		    TOPSPEED_CH_Len		700		//クランク、ハーフ直後のこの距離未満はカーブ進入時のブレーキなし

//クランク
volatile int		  i_C_TOPSPEED	=		30;		//クランク(入) 28
volatile int		  i_C_TOPSPEED2	=		50;		//クランク(出)

//白黒反転
volatile char     WB_hanten[2][5] = {{0,1,0,0,0},
                                     {0,0,1,0,0}};//0:通常 1:白黒反転

volatile char     WB_hanten_Len[2][5] = {{1000,1000,1000,1000,1000},
                                         {1000,1000,1000,1000,1000}};//反転モードの距離

//-------------------------------------------------------------
//ハーフ
volatile int		  i_H_TOPSPEED	=		40;		//ハーフ（侵入）
volatile int		  i_H_TOPSPEED2	=		40;		//ハーフ(斜め)

//**********************************************************************
// setup
//**********************************************************************
void setup() {
  // RMC-RA4M1基板上のDIPスイッチ、LED
  pinMode( 25, INPUT );
  pinMode( 26, INPUT );
  pinMode( 13, OUTPUT );
  digitalWrite( 13, 1 );                // D13 LED 消灯

  // モータ
  pinMode( 67, OUTPUT );                // 右前モータ方向
  pinMode( 68, OUTPUT );                // 左前モータ方向
  pinMode( 69, OUTPUT );                // ステアリングモータ方向
  pinMode( 70, OUTPUT );                // 右後モータ方向
  pinMode( 77, OUTPUT );                // 左後モータ方向
  pinMode( 50, OUTPUT );                // 左後モータ フリー・ブレーキ
  pinMode( 51, OUTPUT );                // 右前モータ フリー・ブレーキ
  pinMode( 52, OUTPUT );                // 左前モータ フリー・ブレーキ
  pinMode( 55, OUTPUT );                // 右後モータ フリー・ブレーキ

  setGPTterminal( 6,  3 );                              // P603(GTIOC7A):ステアリングPWM
  setGPTterminal( 6, 10 );                              // P610(GTIOC5B):左前モータPWM
  setGPTterminal( 6,  9 );                              // P609(GTIOC5A):右前モータPWM
  setGPTterminal( 6,  8 );                              // P608(GTIOC4B):右後モータPWM
  setGPTterminal( 1, 15 );                              // P115(GTIOC4A):左後モータPWM
  GTIOC7A = 0;                                          // ステアリングPWMのON幅の設定
  startPWM_GPT7( GTIOCA , DIV1, MOTOR_CYCLE );          // ステアリングPWMの周期設定(GPT7 GTIOCAを使用)
  GTIOC5B = 0;                                          // 左前モータPWMのON幅の設定
  GTIOC5A = 0;                                          // 右前モータPWMのON幅の設定
  startPWM_GPT5( GTIOCA | GTIOCB, DIV1, MOTOR_CYCLE );  // 左右前モータPWMの周期設定(GPT5 GTIOCA,Bを使用)
  GTIOC4B = 0;                                          // 右後モータPWMのON幅の設定
  GTIOC4A = 0;                                          // 右後モータPWMのON幅の設定
  startPWM_GPT4( GTIOCA | GTIOCB, DIV1, MOTOR_CYCLE );  // 左右後モータPWMの周期設定(GPT4 GTIOCA,Bを使用)

  // A/D変換
  ad.useCh( 13 );                       // D39端子 アナログセンサ左
  ad.useCh( 12 );                       // D40端子 アナログセンサ右
  ad.useCh( 23 );                       // D65端子 角度センサ（ポテンショメータ）
  ad.useCh( 18 );                       // D66端子 電圧
  ad.useCh(  8 );                       // D61端子 CN4 5pin　坂センサ（ポテンショメータ）
  ad.useCh(  2 );                       // TSL1401 D17
  ad.useCh(  0 );                       // IR R
  ad.useCh(  1 );                       // IR L
  ad.start();

  // 圧電スピーカー
  sp.begin( 2 , GTIOCA, 1 , 13 , 4000 ); // GPT2のGTIOCAを使用、端子はP113

  // プッシュスイッチ
  sw4.begin( 45, 1, 1, 1000, 1000 );    // SW4 端子,論理(1=反転),プルアップあり,連続押し2回目の時間,連続の時間
  sw3.begin( 47, 1, 1, 500, 50 );       // SW3
  sw2.begin( 46, 1, 1, 500, 50 );       // SW2
  sw1.begin( 48, 1, 1, 500, 50 );       // SW1
  sw0.begin( 49, 1, 1, 500, 50 );       // SW0

  // センサ基板
  pinMode( 35, INPUT );
  pinMode( 36, INPUT );
  pinMode( 37, INPUT );
  pinMode( 38, INPUT );
  pinMode( 41, INPUT );
  pinMode( 42, INPUT );

  // CN4の入力４端子
  pinMode( 61, INPUT );
  pinMode( 62, INPUT );
  pinMode( 63, INPUT );
  pinMode( 64, INPUT );

  // LED(RGB)
  pinMode(  4, OUTPUT );
  pinMode(  5, OUTPUT );
  pinMode(  6, OUTPUT );
  pinMode(  7, OUTPUT );
  digitalWrite( 6 , 0 );
  led_out( 0 );

  //TSL1401
  pinMode(  8, OUTPUT );
  pinMode(  9, OUTPUT );
  digitalWrite( 8 , 0 );
  digitalWrite( 9 , 0 );

  startGPT0_Encoder( 3, 0 , 1, 8 );     // 2相エンコーダ 0A=P300 0B=P108を使用
  //startGPT0_Encoder( 3, 0 , 0, 0 );   // 1相エンコーダ 0A=P300を使用

  // AGT 1msごとの割り込み処理の設定 PCLKB=24MHz ∴TIMER_SOURCE_DIV_1(1分周)なら、1/(24e6*1) * 24000 = 1ms  設定は１小さい値である23999を設定する
  fsp_timer.begin(TIMER_MODE_PERIODIC, AGT_TIMER, 1, 23999, 1, (timer_source_div_t)TIMER_SOURCE_DIV_1, AGTCallback);
  IRQManager::getInstance().addPeripheral(IRQ_AGT, (void*)fsp_timer.get_cfg());
  fsp_timer.setup_overflow_irq(12);// 割り込み優先度を12に設定
  fsp_timer.open();

  // GPTタイマー設定 カメラ処理用 1kHz = 1ms周期
  gpt_timer.begin(TIMER_MODE_PERIODIC,GPT_TIMER,
        1,          // 使用するGPTチャンネル
        1000.0f,    // 周波数 1000Hz
        50.0f,      // デューティ比
        GPTCallback
  );
  gpt_timer.setup_overflow_irq(4);// 割り込み優先度を4に設定
  gpt_timer.open();
  gpt_timer.start();

  gpt3_timer.begin(TIMER_MODE_PERIODIC,GPT_TIMER,
    3,              // GPT3
    1000.0f,        // 1000Hz = 1ms周期
    0.0f,           // デューティ比（割り込み用途なので0）
    GPT3Callback
  );
  gpt3_timer.setup_overflow_irq(3);// 割り込み優先度を3に設定
  gpt3_timer.open();
  gpt3_timer.start();



  Serial.begin( 9600 );                 // シリアル通信を使用
#ifdef DEBUG_PRINT
  while( !Serial ) {
    // シリアル接続されるまで待つ
    if( cnt1 >= 3000 ) break;           // タイムアウト
  }
#endif

  Serial.print( "\033[H" );             // デバッグ用画面クリア
  Serial.print( "\033[2J" );

  if( !SD.begin( 2.4e6, CS1 ) ) {       // 通信速度Hz(e6=10の6乗),microSDのCS1(pins_arduino.hで定義)
    f_err_sd = 1;
    Serial.println( "microSDが認識されません!" );       // microSDは認識されず(刺しているのに認識されない場合は2.4e6の値を小さくしてください)
  } else {
    Serial.println( "microSDを認識しました。" );        // microSD認識OK!
    SdFile::dateTimeCallback( &set_microSD_dateTime );  // コールバック関数の定義（日付と時刻を返す関数を登録）
  }

  if( f_err_sd != 0 ) {
    // microSD処理にエラーがあれば音を鳴らし、3秒間LEDの点灯方法を変える
    sp.setSpPattern( 0xcccc );
    cnt1 = 0;
    while( cnt1 < 3000 ) {
      if( cnt1 % 200 < 100 ) {
        led_out( 0x4 );
      } else {
        led_out( 0x0 );
      }
    }
  }

  angle0_ad  = AD_023;                  // 0度の位置記憶

  // マイコンカーの状態初期化
  motor_st( 0 );
  motor_mode_f( BRAKE, BRAKE );
  motor_mode_r( BRAKE, BRAKE );
  motor_f( 0, 0 );
  motor_r( 0, 0 );

  if(dipsw_get() == 3){//ログ取得モード
    //sp.setSpPattern( 0xf0f0 );
    cnt1 = 0;
    while( cnt1 < 1000 ) {
      if( cnt1 % 200 < 100 ) {
        led_out( 0x5 );
      } else {
        led_out( 0x0 );
      }
    }
    led_out( 0x0 );

    log_pattern= 1;//ログ出力モード
  }else{

    if( df_debug != 0 ) {
      // デバッグモードが１なら音を鳴らし、1.5秒間LEDの点灯方法を変える
      sp.setSpPattern( 0xf0f0 );
      cnt1 = 0;
      while( cnt1 < 1000 ) {
        if( cnt1 % 200 < 100 ) {
          led_out( 0x5 );
        } else {
          led_out( 0x0 );
        }
      }
    }
  
    if(dipsw_get() == 1){
      run_mode = 1;
      while( cnt1 < 1000 ) {
        if( cnt1 % 200 < 100 ) {
          led_out( 0x4 );
        } else {
          led_out( 0x0 );
        }
      }
      led_out( 0x0 );

    }else if(dipsw_get() == 2){
      run_mode = 2;
      while( cnt1 < 1000 ) {
        if( cnt1 % 200 < 100 ) {
          led_out( 0x1 );
        } else {
          led_out( 0x0 );
        }
      }
      led_out( 0x0 );

    }else{
      run_mode = 0;
    }

    sp.setSpPattern( 0x8000 );            // 初期化終了
    f_setup_end = 1;                      // setup完了
  }

  //df_debug = 1; //モータ出力停止時に有効化する
}

//**********************************************************************
// loop
//**********************************************************************
void loop() {
  int i;
  int cnt1_old = 0;

  // microSDへのログ保存処理
  if( f_err_sd == 0 ) {
    switch( log_pattern ) {
      case 0:
        // 待機
        if( log_st == LOG_INIT ) {
          log_pattern = 991;
        }
        break;
      
      case 1://ログ出力モード
        // 連番の読み込み
        i = 0;
        while( pushsw_get() == 0 ) ;//スイッチ入力待ち
        while( pushsw_get() == 1 ) ;//スイッチを離すまで待つ

        //Serial.println( "microSDのrenban.txtを読み込みます。" );
        microSD = SD.open( "renban.txt", FILE_READ );
        if( microSD != 0 ) {
          int length = microSD.available();
          if( length > 8 ){
            length = 8;
          }
          microSD.read( _fn_buf, length );
          sscanf( _fn_buf, "%d", &i );//renban.txtに記載されている値をiに取得 ※iの値を変更すると、最新ではなく過去のログも取得できます。
          if( i < 0 || i >= 99999 ) {
              i = 0;
          }
          microSD.close();
          log_pattern = 2;
        } else {
          Serial.println( "renban.txtが開けませんのでログ出力モードが使用できません" );
          log_pattern = 995;
        }
        break;
      
      case 2://i 番目のログを出力する
        sprintf( _fn_buf, "log%05d.csv", i );
        Serial.println(  _fn_buf);
        microSD = SD.open(  _fn_buf, FILE_READ );//i番目のログをオープン

        if( microSD != 0 ) {
          //long length = microSD.available();//i番目のログのサイズを取得
          long long length = microSD.size();//i番目のログのサイズを取得
          //Serial.println( length);
          while( length > 0 ) {
            int readLength;

            if( length > 128 ) {
              readLength = 128;
            } else {
              readLength = length;
            }

            microSD.read( _log_buf, readLength );

            // 文字列として扱うための終端
            _log_buf[readLength] = '\0';

            Serial.print( _log_buf );
            length -= readLength;

            //高速、連続出力で値がおかしくなるので待ち時間を追加
            while(cnt1 <= cnt1_old + 1);//数値を大きくするほど安全ですが、出力時間が長くなります
            cnt1_old = cnt1;
          }
          Serial.println("log END");
          log_pattern = 995;//終了

        }else {
          Serial.print(  _fn_buf);
          Serial.println( "が開けませんのでログ出力モードが使用できません" );
          log_pattern = 995;
        }
        break;

      case 991:
        // 連番の読み込み
        i = 0;
        Serial.println( "microSDのrenban.txtを読み込みます。" );
        microSD = SD.open( "renban.txt", FILE_READ );
        if( microSD != 0 ) {
          int length = microSD.available();
          if( length > 8 ){
            length = 8;
          }
          microSD.read( _fn_buf, length );
          sscanf( _fn_buf, "%d", &i );
          if( i < 0 || i >= 99999 ) {
              i = 0;
          }
          microSD.close();
        } else {
          Serial.println( "renban.txtが開けませんので「log00001.csv」でファイルを作成します。" );
        }

        // 連番ファイルを一度、削除
        if( SD.exists( "renban.txt" ) ) {
          SD.remove( "renban.txt" );
        }

        // 連番ファイルを新規に作成
        microSD = SD.open( "renban.txt", FILE_WRITE );
        if( microSD != 0 ) {
          sprintf( _fn_buf, "%d", i + 1 );
          microSD.println( _fn_buf );
          microSD.close();
        }

        // 新しい番号でログファイル作成
        sprintf( _fn_buf, "log%05d.csv", i + 1 );
        microSD = SD.open( _fn_buf, FILE_WRITE );
        if( microSD != 0 ) {
          Serial.print( _fn_buf );
          Serial.println( "でログファイルを作成します。" );
          log_pattern = 992;
        } else {
          f_err_sd = 1;
          Serial.println( "ログファイルが作成できません。" );
          log_pattern = 999;
        }
        break;

      case 992:
        // 最初に書き込む内容
        microSD.println( "ms,pattern,center,wide,angle,m_sv,m_lf,m_rf,m_lr,m_rr,enc,saka_ad,IR_sa,IR_saka_flag,mode,Max,Min,Ave,tsl1401_WB_ave,tsl1401_EXtime" );
        log_st = LOG_INIT_END;
        log_pattern = 993;
        break;

      case 993:
        if( log_st == LOG_WRITE ) {
          log_pattern = 994;
        }
        break;

      case 994:
        if( log_write != log_read ) {    // 保存するログが更新されたらmicroSDにログを書き込み
         // char _log_buf[8];
         // sprintf( _log_buf, "%04d", convertBCD_CharToLong( log_buff[log_read].dsensor & 0x0f) );  // センサの値は2進数8桁で表示
          microSD.print( log_buff[log_read].time );
          microSD.print( "," );
          microSD.print( log_buff[log_read].ptn );
          microSD.print( "," );
          microSD.print( log_buff[log_read].Center );
          microSD.print( "," );
          microSD.print( log_buff[log_read].Wide );
          microSD.print( "," );
          microSD.print( log_buff[log_read].angle );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].st );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].lf );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].rf );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].lr );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].rr );
          microSD.print( "," );
          microSD.print( log_buff[log_read].encoder );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].saka_ad );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].IR_sa );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].IR_saka_flag );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].camera_mode );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].camera_Max );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].camera_Min );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].camera_Ave );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].tsl1401_WB_ave );
          microSD.print( "," );
          microSD.print( (int)log_buff[log_read].tsl1401_EXtime );
          microSD.println( "" );

          log_read++;
          if( log_read >= LOG_MAX ) {
            log_read = 0;
          }
        } else if( log_st != LOG_WRITE ) {  // 最新のログが保存されていて、書き込みでないならログ処理終了
          log_pattern = 995;
        }
        break;

      case 995:
        microSD.close();                // 必ずcloseしないと、ファイルが残らない
        log_pattern = 999;
        break;

      case 999:
        // 何もしない
        break;
    }
  }
}

///*****************************************************************
// 1msごとの割り込み処理（カメラ割り込みより優先度　高い）
///*****************************************************************
void GPT3Callback(timer_callback_args_t __attribute((unused)) * p_args){
  static int enc_buff = 0;              // １回前のエンコーダ値
  static int i_Timer10 = 0;
  static int si_Encoder1_buf[10] = {0}; 
  int i;

  cnt_start++;
  cnt1++;
  if( pattern >= 10 && pattern <= 1000 ) {
    cnt_check_sen++;
    cnt_check_enc++;
    ul_cnt_straight_time_1ms++;
	  ul_cnt_curve_time_1ms++;
  }

  if( f_setup_end == 0 ) {              // セットアップ実行中はここで終わり
    return;
  }

  // エンコーダ制御　ここから
  i = INT_GPT0_CNT;
  si_Encoder1_buf[i_Timer10]  = (i - enc_buff)/2;
  enc_total += si_Encoder1_buf[i_Timer10];
  if(enc_total < 0)enc_total = 0;
  if((i - enc_buff)%2 == 0){
    enc_buff = i;
  }else{
    enc_buff = i - 1;
  }
 
  i = 0;
	for(int k = 0; k < 10; k++)i += si_Encoder1_buf[k];
	enc = i;

  i_Timer10++;
  if(i_Timer10 >= 10)i_Timer10 = 0;
  //エンコーダ関連　ここまで

  
  // 10回中1回実行する処理
/*  switch( cnt_start % 10 ) {
    case 0:
    case 5: //5msに１回ログ保存する
 */ 
  if(cnt_start%3 == 0){//3msに１回ログ保存する
      if( log_st == LOG_WRITE) {
        log_buff[log_write].time    = cnt_start;
        log_buff[log_write].ptn     = pattern;
        log_buff[log_write].Center = Center;
        log_buff[log_write].Wide = Wide;
        log_buff[log_write].angle   = ang;

        log_buff[log_write].lf      = log_raw.lf;
        log_buff[log_write].rf      = log_raw.rf;
        log_buff[log_write].lr      = log_raw.lr;
        log_buff[log_write].rr      = log_raw.rr;
        log_buff[log_write].st      = log_raw.st;
        log_buff[log_write].encoder = enc;

        log_buff[log_write].saka_ad = saka;
        log_buff[log_write].IR_sa = IR_sa;
        log_buff[log_write].IR_saka_flag = IR_saka_flag;

        log_buff[log_write].camera_mode = camera_mode;
        log_buff[log_write].camera_Max = camera_Max;
        log_buff[log_write].camera_Min = camera_Min;
        log_buff[log_write].camera_Ave = camera_Ave;

        log_buff[log_write].tsl1401_WB_ave = tsl1401_WB_ave;
        log_buff[log_write].tsl1401_EXtime = tsl1401_EXtime;

        //log_buff[log_write].vbat = (int)(vbat*100);
      
        log_write++;
        if( log_write >= LOG_MAX ) {
          log_write = 0;
        }
      }
      //break;
  }

}

///*****************************************************************
// 1msごとの割り込み処理（サンプルプログラムの実測で30usで終了）（カメラ割り込みより優先度　低い）
///*****************************************************************
void AGTCallback(timer_callback_args_t __attribute((unused)) * p_args)
{
  //static int enc_buff = 0;              // １回前のエンコーダ値
  static int i_Timer10 = 0;
  //static int si_Encoder1_buf[10] = {0}; 
  int i,x,r,f;
  unsigned char b;
  static int IR_L_tmp,IR_R_tmp;

  ang_old = ang;//前回値の保存
  ang  = getServoAngle();
  saka = getSakaAngle();
  vbat = AD_018 * 5.00 / (16383/3);    // 16383:5.00V = AD_018 : 1/3*VBAT

  IR_L_tmp = AD_001;
  IR_R_tmp = AD_000;

  //cnt_lcd++;
  //f_lcd = 1;

  sp.sp1msProcess();                    // 圧電スピーカー処理

  if( f_setup_end == 0 ) {              // セットアップ実行中はここで終わり
    return;
  }

  //走行側で使用するカメラ値の取得　※この割り込み処理中にカメラ値が更新される可能性があるため、現時点の値を保存し使用する
  //if((TSL1401_TARGET - 2000) < tsl1401_Min2){//明るさの最小値が 目標値-2000 より小さいときは異常なので更新しない

    Wide_old = Wide;

    Center = tsl1401_Center;
    Wide = tsl1401_Wide;
    camera_Max = tsl1401_Max2;
    camera_Min = tsl1401_Min2;
    camera_Ave = tsl1401_Ave;
 // }
  //走行側で使用するカメラ値の取得 ここまで


  if(pattern == 0){//走行開始前はフルカラーLEDで白線のセンター位置をわかるようにする
    if(Wide == 0){
      led_out(0x00);
    }else if(Wide > 50){
      led_out(0x07);

    }else if(Center < -12){
      led_out(0x01);
    }else if(Center < -4){
      led_out(0x03);

    }else if(Center < 4){
      led_out(0x02);

    }else if(Center < 12){
      led_out(0x06);
    }else{
      led_out(0x04);
    }
  }

#ifdef DEBUG_PRINT
  static int print_cnt = 0;
  print_cnt++;

  //camera_mode = 4;//白黒反転モード

  if(print_cnt >= 100 ){//100msに1回printfする
    for(int i = TSL1401_LineStart; i <=TSL1401_LineStop; i+=1)Serial.print(BinarizationData[i]);
/*
    for(int i = TSL1401_LineStart; i <=TSL1401_LineStop; i+=1){
      Serial.print(ImageData[i]);
      Serial.print(",");
    }
*/
    //Serial.print(" Max2 = ");Serial.print(tsl1401_Max2);
    //Serial.print(" Min2 = ");Serial.print(tsl1401_Min2);
    //Serial.print(" Center = ");Serial.print(tsl1401_Center64);
    //Serial.print(" Wide = ");Serial.print(tsl1401_Wide);
    Serial.print(" Max = ");Serial.print(camera_Max);
    Serial.print(" Min = ");Serial.print(camera_Min);
    Serial.print(" Center = ");Serial.print(Center);
    Serial.print(" Wide = ");Serial.print(Wide);
    //Serial.print(" Lsensor = ");Serial.print(tsl1401_Lsensor);
    //Serial.print(" Rsensor = ");Serial.print(tsl1401_Rsensor);
    Serial.print(" mode = ");Serial.print(camera_mode);
    Serial.print(" WB_ave= ");Serial.print(tsl1401_WB_ave);
    Serial.print(" EXtime= ");Serial.print(tsl1401_EXtime);
    Serial.println("");
    print_cnt = 0;
  }
  return;
#endif
  

  servoControl();                       // ステアリングモータ制御（中心線トレース）実測で0.84usで実行
  servoControl_IR();                    // ステアリングモータ制御（中心線トレース）赤外線センサー用
  servoControl2();                      // ステアリングモータ制御（角度）          実測で0.94usで実行

  //Serial.println(saka);
  //Serial.println(ang);

  //赤外線センサーのキャリブレーション
  switch(IR_calib_flag){
    case 0:
      if( pushsw_get() == 1 ) {
          angle0_ad  += ang;                  // 0度の位置記憶
          sp.setSpPattern( 0x8000 );
          IR_calib_flag = 1;
      }
      return;//キャリブレーション未完了なのでここで終わり
    case 1:
    case 2:
    case 3:
    case 4:
      if(IR_calib_flag == 1){
        motor_st(15);
        if(ang < -2000){//R
          IR_calib_flag = 2;
        }
      }else if(IR_calib_flag == 2){
        motor_st(-15);
        if(2000 < ang){//L
          IR_calib_flag = 3;
        }
      }else if(IR_calib_flag == 3){
        motor_st(15);
        if(ang < -2000){//R
          IR_calib_flag = 4;
        }
      }else if(IR_calib_flag == 4){
        motor_st(-15);
        if(0 < ang){//L
          IR_calib_flag = 5;
          motor_st(0);
        }
      }

      //最大値、最小値の更新
      IR_max[0] = max(IR_max[0],IR_R_tmp);
      IR_min[0] = min(IR_min[0],IR_R_tmp);
      IR_max[1] = max(IR_max[1],IR_L_tmp);
      IR_min[1] = min(IR_min[1],IR_L_tmp);
      return;//キャリブレーション未完了なのでここで終わり

    case 5:
    default://キャリブレーション完了
      break;
  }
  //赤外線センサーのキャリブレーション完了済みの場合はこの下が実行される

  IR_R = 100 * (IR_R_tmp - IR_min[0]) / (IR_max[0] - IR_min[0]);
  IR_L = 100 * (IR_L_tmp - IR_min[1]) / (IR_max[1] - IR_min[1]);
  IR_sa = (IR_R - IR_L)/5;
  //Serial.println(IR_sa);
/*
  Serial.print(IR_L);
  Serial.print(" ");
  Serial.print(IR_R);
  Serial.print(" ");
  Serial.print(IR_R - IR_L);
  Serial.print(" ");
  Serial.print(IR_L_tmp);
  Serial.print(" ");
  Serial.print(IR_R_tmp);
  Serial.print(" ");
  Serial.print(IR_min[1]);
  Serial.print(" ");
  Serial.print(IR_max[1]);
  Serial.print(" ");
  Serial.print(IR_min[0]);
  Serial.print(" ");
  Serial.println(IR_max[0]);
  return;
*/





 
 #ifndef DEBUG_PRINT
  if( pattern >= 10 && pattern <= 1000 ) {
    //if( df_debug == 0 ) {
      if(cnt_start >=  MAXTIME * 10LL){//走行時間終了
        pattern = 1001;
      }
    if( df_debug == 0 ) {  
      // 脱輪時の停止処理（カメラ）
      if( (IR_saka_flag == 0) && (Wide  == 0 || check_crossline() == 1) ) {
        if( cnt_check_sen >= 300 ) {
          pattern = 1001;
        }
      } else {
        cnt_check_sen = 0;
      }
  
      if( enc <= 5 || pushsw_get() == 1) {                    // 脱輪時の停止処理（ロータリエンコーダ）|| スイッチ長押し(メモ:電源強制オフではログが保存されない)
        if( cnt_check_enc >= 300 ) {
          pattern = 1001;
        }
      } else {
        cnt_check_enc = 0;
      }

    }
  }
  #endif

  //////////////// 走行処理 ////////////////
  switch( pattern ) {
    case 00:
#if 0 // ステアリングモータの角度制御実験用
      set_angle = +10 * 48;             // +で左 -で右にハンドルを切ります
      motor_st( pwm_kakudo );
      break;
#endif
      // プッシュスイッチ押下待ち
      motor_st( 0 );
      if( pushsw_get() == 1 ) {
        sp.setSpPattern( 0x8000 );
        led_out( 0 );
        led_out_m( 0 );
        pattern = 1;
        cnt1 = 0;
        break;
      }
      
      if( startbar_get() == 1 ) {
        led_out_m( (cnt1%100) < 3 );      // LED点滅 早い
      }else{
        led_out_m( (cnt1%500) < 3 );      // LED点滅　遅い
      }
      break;

    case 01:
      // プッシュスイッチが離されたら
      if( pushsw_get() == 0 && cnt1 >= 50 ) {
        log_st = LOG_INIT;              // ログ処理開始（ファイルオープンなど)

        cnt1 = 0;
        pattern = 3;
        break;
      }

      break;

    case 03:
      // microSDの初期化待ち
      if( log_st == LOG_INIT_END ) {    // 初期化が終わったら
        pattern = 4;
      }
      if( f_err_sd != 0 ) {
        pattern = 4;
      }
      break;

    case 04:
      // スタートバー開待ち
      motor_st( 0 );        
      led_out( 0x04 >> (cnt1/50) % 4 ); // スタートバー開待ちは、LEDを高速で点滅させる
      if( startbar_get() == 0 ) {       // スタートバーの反応が無くなったら（開いたら）
        led_out( 0x0 );
        cnt_start = 0;
        cnt1 = 0;
        cnt_check_sen = 0;
        cnt_check_enc = 0;
        enc_total = 0;
        enc_kizyun = 0;
        ul_cnt_straight_time_1ms = 0;
        log_st = LOG_WRITE;             // ログ保存開始
        i_Center_offset = 0;
        pattern = 10;
      }
      break;

    case 10://スタート直後

      if(enc_total < 200){
        camera_mode = 1;//視野を狭くする

        set_angle = 0;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );

      }else{
        camera_mode = 0;//通常
        motor_st( pwm_trace /2 );
      }
      
      if( enc >= i_TOPSPEED ) {// 直線スピード
          motor_f( 0, 0 );
          motor_r( 0, 0 );
      }else{
          motor_f( 100, 100 );
          motor_r( 100, 100 );
      }

      if(700 < enc_total){
          camera_mode = 0;//通常
          pattern = 11;
          ul_cnt_curve_time_1ms = 0;
      }
      break;

    case 11:
      // 通常トレース
      motor_st( pwm_trace );

      if(ang < -400){//右カーブ

        if(camera_mode != 1){
          i_Center_offset = (ang+400) / i_Center_offset_Angle ;//カーブで寄せる
          if(i_Center_offset > i_Center_offset_MAX )i_Center_offset = i_Center_offset_MAX;
          if(i_Center_offset < -i_Center_offset_MAX )i_Center_offset = -i_Center_offset_MAX;
        }else{
          i_Center_offset = 0;
        }

        if((ang - ang_old < 0) && (Cu_flag == 0)){//直線からカーブへ
          if(ul_cnt_straight_time_1ms >= 30 && (enc_total - enc_kizyun > 100)  && (enc > Cu_BRAKE_SP)){//あまり直線を走っていない時はブレーキしないように && クランクなどの直後は無視
					  if(enc_total > 500 && (enc_total - enc_kizyun ) < TOPSPEED_CH_Len ){//クランク、ハーフ直後はブレーキしない
						  ul_cnt_straight_time_1ms = Cu_BRAKE_time + 1;//クランク直後のカーブはまだクランクの抜けなのでブレーキ不要
					  }else{
						  ul_cnt_straight_time_1ms = 0;
					  }
				  }
          Cu_flag = 1;
        }
				
			  if(ul_cnt_straight_time_1ms <= Cu_BRAKE_time && (enc_total - enc_kizyun ) >= 100){//カーブ進入時のブレーキ
				
				  motor_st( pwm_trace *2 );
				
				  motor_f( Cu_BRAKE_out , Cu_BRAKE_Fin );
          motor_r( Cu_BRAKE , Cu_BRAKE );

        }else if(( ul_cnt_curve_time_1ms <= Cu_N_time) ||  (ang < -3000)){//カーブ前半
          if(enc >= i_TOPSPEED - (-ang / i_SPEED_DOWN)){
            x=((i_TOPSPEED -(-ang / i_SPEED_DOWN))-enc)*2;	
				    r = x;
				    f = x;

				    if(x < -20) x = -20;
				    if(r < -40) r = -40;
				    if(f < -30) f = -30;
				
				    motor_f( x, r );
            motor_r( f, r );	
          }else{
            motor_f( MOTOR_OUT_BASE, MOTOR_OUT_BASE - (-ang / i_MOTOR_in_F) );
            motor_r( MOTOR_OUT_BASE - (-ang / i_MOTOR_out_R), MOTOR_OUT_BASE - (-ang / i_MOTOR_in_R) );
          }

        }else{//カーブ後半
          if(enc >= i_TOPSPEED - (-ang / i_SPEED_DOWN_N)){
            x=((i_TOPSPEED -(-ang / i_SPEED_DOWN_N))-enc)*2;	
				    r = x;
				    f = x;

				    if(x < -5) x = -5;
				    if(r < -5) r = -5;
				    if(f < -5) f = -5;
				
				    motor_f( x, r );
            motor_r( f, r );	
          }else{
            motor_f( MOTOR_OUT_BASE, MOTOR_OUT_BASE - (-ang / i_MOTOR_in_F_N) );
            motor_r( MOTOR_OUT_BASE - (-ang / i_MOTOR_out_R_N), MOTOR_OUT_BASE - (-ang / i_MOTOR_in_R_N) );
          }
        }
        

      }else if(400 < ang){//左カーブ

        if(camera_mode != 1){//坂中でなければ
          i_Center_offset = (ang-400) / i_Center_offset_Angle ;//カーブで寄せる
          if(i_Center_offset > i_Center_offset_MAX )i_Center_offset = i_Center_offset_MAX;
          if(i_Center_offset < -i_Center_offset_MAX )i_Center_offset = -i_Center_offset_MAX;
        }else{
          i_Center_offset = 0;
        }

        if((ang - ang_old > 0) && (Cu_flag == 0)){//直線からカーブへ
          if(ul_cnt_straight_time_1ms >= 30 && (enc_total - enc_kizyun > 100)  && (enc > Cu_BRAKE_SP)){//あまり直線を走っていない時はブレーキしないように && クランクなどの直後は無視
					  if(enc_total > 500 && (enc_total - enc_kizyun ) < TOPSPEED_CH_Len ){//クランク、ハーフ直後はブレーキしない
						  ul_cnt_straight_time_1ms = Cu_BRAKE_time + 1;//クランク直後のカーブはまだクランクの抜けなのでブレーキ不要
					  }else{
						  ul_cnt_straight_time_1ms = 0;
					  }
				  }
          Cu_flag = 1;
        }
        
         if(ul_cnt_straight_time_1ms <= Cu_BRAKE_time && (enc_total - enc_kizyun ) >= 100){//カーブ進入時のブレーキ
				
				  motor_st( pwm_trace *2 );
				
				  motor_f( Cu_BRAKE_Fin, Cu_BRAKE_out );
          motor_r( Cu_BRAKE, Cu_BRAKE );

        }else if((ul_cnt_curve_time_1ms <= Cu_N_time) || (ang > 3000)){//カーブ前半
          if(enc >= i_TOPSPEED - (ang / i_SPEED_DOWN)){
            x=((i_TOPSPEED -(ang / i_SPEED_DOWN))-enc)*2;
				    r = x;
				    f = x;	
	
				    if(x < -20) x = -20;
				    if(r < -40) r = -40;
				    if(f < -30) f = -30;
				
				    motor_f( r, x );
            motor_r( r, f );
          }else{
            motor_f( MOTOR_OUT_BASE - (ang / i_MOTOR_in_F), MOTOR_OUT_BASE );
            motor_r( MOTOR_OUT_BASE - (ang / i_MOTOR_in_R), MOTOR_OUT_BASE - (ang / i_MOTOR_out_R) );
          }

        }else{//カーブ後半
          if(enc >= i_TOPSPEED - (ang / i_SPEED_DOWN_N)){
            x=((i_TOPSPEED -(ang / i_SPEED_DOWN_N))-enc)*2;
				    r = x;
				    f = x;	
	
				    if(x < -5) x = -5;
				    if(r < -5) r = -5;
				    if(f < -5) f = -5;
				
				    motor_f( r, x );
            motor_r( r, f );
          }else{
            motor_f( MOTOR_OUT_BASE - (ang / i_MOTOR_in_F_N), MOTOR_OUT_BASE );
            motor_r( MOTOR_OUT_BASE - (ang / i_MOTOR_in_R_N), MOTOR_OUT_BASE - (ang / i_MOTOR_out_R_N) );
          }
        }
      }else{//直線
        i_Center_offset = 0;

        ul_cnt_curve_time_1ms = 0;

        if(Cu_flag == 1){//カーブから直線へ
          if(ul_cnt_straight_time_1ms >= 60){//カーブを一定時間走っていたら＝あまりカーブを走っていない時（後輪滑り後）はフリーにしたくない
					  ul_cnt_straight_time_1ms = 0;
				  }

          Cu_flag = 0;
        }

        if(ul_cnt_straight_time_1ms <= Cu_FREE_time && (enc_total - enc_kizyun > 700)){//カーブ終わりから一定時間内　＆＆　クランク、ハーフからの復帰直後ではない
          if(Center < -10) {//車体左寄り
					  motor_f(95 , 100 );
				
				  }else if(Center > 10) {//車体右寄り
					  motor_f(100 , 95 );
					
				  }else{
					  motor_f(100 , 100 );
				  }
          motor_r( 0, 0 );

        }else if( enc >= i_TOPSPEED ) {// 直線スピード
          motor_f( 0, 0 );
          motor_r( 0, 0 );
        
        }else if(Center < -10) {//車体左寄り
				
				  motor_f(95 , 100 );
				  motor_r(100 , 100 );
			  }else if(Center > 10) {//車体右寄り
				
				  motor_f(100 , 95 );
				  motor_r(100 , 100 );

        } else {
          motor_f( 100, 100 );
          motor_r( 100, 100 );
        }
      }

      if( -1440 < ang && ang < 1440 ) {
        if(enc_kizyun == 0 || (enc_total - enc_kizyun > 100)){
          if( check_crossline() == 1 ) {    // クロスラインチェック
            cnt1 = 0;

            if(run_mode != 0 && WB_hanten[run_mode-1][c_cnt] == 1){//クランクではなく白黒反転モード
              pattern = 71;
            }else{
              pattern = 21;
            }

            enc_kizyun = enc_total;         // ここを基準とする
            i_Center_offset = 0;
            break;

          }else if( check_leftline() == 1 ) {    // 左ハーフラインチェック
            cnt1 = 0;
            pattern = 51;
            enc_kizyun = enc_total;         // ここを基準とする
            i_Center_offset = 0;
            break;
            
          }else if( check_rightline() == 1 ) {     // 右ハーフラインチェック
            cnt1 = 0;
            pattern = 61;
            enc_kizyun = enc_total;         // ここを基準とする
            i_Center_offset = 0;
            break;
          }
        }
      }


      if(saka_cnt < saka_max){
        if( -1440 < ang && ang < 1440 ) {
          // 上り坂チェック
          if( saka >= 7000) {
            cnt_up++;
          } else {
            cnt_up = 0;
          }

          if( cnt_up >= 10 ) {              // 上り坂チェック
            cnt_up = 0;
            cnt1 = 0;
            saka_cnt++;
            enc_kizyun = enc_total;         // ここを基準とする
            IR_saka_flag = 0;
            camera_mode = 1;
            pattern = 101;
            break;
          }
        }else{
          cnt_up = 0;
        }
      }

      break;

    case 101:
       led_out( 0x4 ); // 赤
      // 上り坂
      if(IR_saka_flag == 0){
        motor_st( pwm_trace );//カメラでトレース

        if(-1500 < ang && ang < 1500){//ハンドルがまっすぐ
          if(-10 < Center && Center < 10){//カメラがラインをとらえている
            if(-5 < IR_sa && IR_sa < 5){//赤外線がラインをとらえている
              IR_saka_flag = 1;//赤外線トレースに変更する
            }
          }
        }
      }else{
        motor_st( pwm_trace_IR );//赤外線でトレース
      }

     
      

      if( enc >= i_TOPSPEED_saka ) {
        fmotor = (i_TOPSPEED_saka-enc)*1;
			  rmotor = (i_TOPSPEED_saka-enc)*1;
	
			  motor_f( fmotor, fmotor );
        motor_r( rmotor, rmotor );
      } else {
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }

      if( enc_total - enc_kizyun >= Saka_Encoder1 ) {  // m進んだら
        enc_kizyun = enc_total;         // ここを基準とする
        IR_saka_flag = 1;
        pattern = 102;
      }
      break;

    case 102:
      led_out( 0x2 ); //緑
      // 上り坂 頂上付近なので強めにブレーキ
      motor_st( pwm_trace_IR );//赤外線トレース

      if( enc >= i_TOPSPEED_saka2 ) {
        fmotor = (i_TOPSPEED_saka2-enc)*5;
			  rmotor = (i_TOPSPEED_saka2-enc)*5;
	
			  motor_f( fmotor, fmotor );
        motor_r( rmotor, rmotor );
      } else {
        motor_f( 100, 100 );
        motor_r( 0, 0 );
      }

      

      if( enc_total - enc_kizyun >= Saka_Encoder2) {  // m進んだら
        enc_kizyun = enc_total;         // ここを基準とする
        pattern = 103;
      }
      break;
  
    case 103:
      led_out( 0x6 ); // 黄
      // 坂上
      motor_st( pwm_trace_IR );//赤外線トレース

      if(ang < -400){//右カーブ

        if((ang - ang_old < 0) && (Cu_flag == 0)){//直線からカーブへ
          if(ul_cnt_straight_time_1ms >= 30 && (enc_total - enc_kizyun > 100)  && (enc > Cu_BRAKE_SP)){//あまり直線を走っていない時はブレーキしないように && クランクなどの直後は無視
					  if(enc_total > 500 && (enc_total - enc_kizyun ) < TOPSPEED_CH_Len ){//クランク、ハーフ直後はブレーキしない
						  ul_cnt_straight_time_1ms = Cu_BRAKE_time + 1;//クランク直後のカーブはまだクランクの抜けなのでブレーキ不要
					  }else{
						  ul_cnt_straight_time_1ms = 0;
					  }
				  }
          Cu_flag = 1;
        }
				
			  if(ul_cnt_straight_time_1ms <= Cu_BRAKE_time && (enc_total - enc_kizyun ) >= 100){//カーブ進入時のブレーキ
				
				  motor_st( pwm_trace_IR *2 );
				
				  motor_f( Cu_BRAKE_out , Cu_BRAKE_Fin );
          motor_r( Cu_BRAKE , Cu_BRAKE );

        }else if(ul_cnt_curve_time_1ms <= Cu_N_time){//カーブ前半
          if(enc >= i_TOPSPEED_saka3 - (-ang / i_SPEED_DOWN_saka)){
            x=((i_TOPSPEED_saka3 -(-ang / i_SPEED_DOWN_saka))-enc)*2;	
				    r = x;
				    f = x;

				    if(x < -10) x = -10;
				    if(r < -20) r = -20;
				    if(f < -20) f = -20;
				
				    motor_f( x, r );
            motor_r( f, r );	
          }else{
            motor_f( MOTOR_OUT_BASE, MOTOR_OUT_BASE - (-ang / i_MOTOR_in_F_saka) );
            motor_r( MOTOR_OUT_BASE - (-ang / i_MOTOR_out_R_saka), MOTOR_OUT_BASE - (-ang / i_MOTOR_in_R_saka) );
          }

        }else{//カーブ後半
          if(enc >= i_TOPSPEED_saka3 - (-ang / i_SPEED_DOWN_N_saka)){
            x=((i_TOPSPEED_saka3 -(-ang / i_SPEED_DOWN_N_saka))-enc)*2;	
				    r = x;
				    f = x;

				    if(x < -5) x = -5;
				    if(r < -5) r = -5;
				    if(f < -5) f = -5;
				
				    motor_f( x, r );
            motor_r( f, r );	
          }else{
            motor_f( MOTOR_OUT_BASE, MOTOR_OUT_BASE - (-ang / i_MOTOR_in_F_N_saka) );
            motor_r( MOTOR_OUT_BASE - (-ang / i_MOTOR_out_R_N_saka), MOTOR_OUT_BASE - (-ang / i_MOTOR_in_R_N_saka) );
          }
        }
        

      }else if(400 < ang){//左カーブ

        if((ang - ang_old > 0) && (Cu_flag == 0)){//直線からカーブへ
          if(ul_cnt_straight_time_1ms >= 30 && (enc_total - enc_kizyun > 100)  && (enc > Cu_BRAKE_SP)){//あまり直線を走っていない時はブレーキしないように && クランクなどの直後は無視
					  if(enc_total > 500 && (enc_total - enc_kizyun ) < TOPSPEED_CH_Len ){//クランク、ハーフ直後はブレーキしない
						  ul_cnt_straight_time_1ms = Cu_BRAKE_time + 1;//クランク直後のカーブはまだクランクの抜けなのでブレーキ不要
					  }else{
						  ul_cnt_straight_time_1ms = 0;
					  }
				  }
          Cu_flag = 1;
        }
        
         if(ul_cnt_straight_time_1ms <= Cu_BRAKE_time && (enc_total - enc_kizyun ) >= 100){//カーブ進入時のブレーキ
				
				  motor_st( pwm_trace_IR *2 );
				
				  motor_f( Cu_BRAKE_Fin, Cu_BRAKE_out );
          motor_r( Cu_BRAKE, Cu_BRAKE );

        }else if(ul_cnt_curve_time_1ms <= Cu_N_time){//カーブ前半
          if(enc >= i_TOPSPEED_saka3 - (ang / i_SPEED_DOWN_saka)){
            x=((i_TOPSPEED_saka3 -(ang / i_SPEED_DOWN_saka))-enc)*2;
				    r = x;
				    f = x;	
	
				    if(x < -10) x = -10;
				    if(r < -20) r = -20;
				    if(f < -20) f = -20;
				
				    motor_f( r, x );
            motor_r( r, f );
          }else{
            motor_f( MOTOR_OUT_BASE - (ang / i_MOTOR_in_F_saka), MOTOR_OUT_BASE );
            motor_r( MOTOR_OUT_BASE - (ang / i_MOTOR_in_R_saka), MOTOR_OUT_BASE - (ang / i_MOTOR_out_R_saka) );
          }

        }else{//カーブ後半
          if(enc >= i_TOPSPEED_saka3 - (ang / i_SPEED_DOWN_N_saka)){
            x=((i_TOPSPEED_saka3 -(ang / i_SPEED_DOWN_N_saka))-enc)*2;
				    r = x;
				    f = x;	
	
				    if(x < -5) x = -5;
				    if(r < -5) r = -5;
				    if(f < -5) f = -5;
				
				    motor_f( r, x );
            motor_r( r, f );
          }else{
            motor_f( MOTOR_OUT_BASE - (ang / i_MOTOR_in_F_N_saka), MOTOR_OUT_BASE );
            motor_r( MOTOR_OUT_BASE - (ang / i_MOTOR_in_R_N_saka), MOTOR_OUT_BASE - (ang / i_MOTOR_out_R_N_saka) );
          }
        }
      }else{//直線
        ul_cnt_curve_time_1ms = 0;

        if(Cu_flag == 1){//カーブから直線へ
          if(ul_cnt_straight_time_1ms >= 60){//カーブを一定時間走っていたら＝あまりカーブを走っていない時（後輪滑り後）はフリーにしたくない
					  ul_cnt_straight_time_1ms = 0;
				  }

          Cu_flag = 0;
        }

       if( enc >= i_TOPSPEED_saka3 ) {// 直線スピード
          motor_f( 0, 0 );
          motor_r( 0, 0 );
        
        } else {
          motor_f( 100, 100 );
          motor_r( 100, 100 );
        }
      }

      if(saka_cnt == 2){//坂２回目は距離を変更する
        if( enc_total - enc_kizyun >= Saka_Encoder3_2 ) {  // m進んだら
          enc_kizyun = enc_total;         // ここを基準とする
          pattern = 104;
        }
      }else{
        if( enc_total - enc_kizyun >= Saka_Encoder3 ) {  // m進んだら
          enc_kizyun = enc_total;         // ここを基準とする
          pattern = 104;
        }
      }
      break;

    case 104:
      led_out( 0x1 ); // 青
      // 下り坂
      if(IR_saka_flag == 0){
        motor_st( pwm_trace );//カメラでトレース

      }else{
        motor_st( pwm_trace_IR );//赤外線でトレース

        if(-1500 < ang && ang < 1500){//ハンドルがまっすぐ
          if(-10 < Center && Center < 10){//カメラがラインをとらえている
            if(-5 < IR_sa && IR_sa < 5){//赤外線がラインをとらえている
              IR_saka_flag = 0;//カメラトレースに変更する
            }
          }
        }
      }

      if( enc >= i_TOPSPEED_saka4 ) {
        motor_f( 0, 0 );
        motor_r( 0, 0 );
      } else {
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }

      if( enc_total - enc_kizyun >= Saka_Encoder4 ) {  // m進んだら
        enc_kizyun = enc_total;         // ここを基準とする
        IR_saka_flag = 0;//カメラトレースに変更する
        pattern = 11;
        camera_mode = 0;
        led_out( 0x0 );
      }
      break;

    case 21:
      led_out( 0x1 );

      // クロスライン通過処理
      if(Wide > 20 || Center < -20 || Center > 20 ){//クロスラインが見えているとき
			  set_angle = 0;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );
		  }else{
			  motor_st( pwm_trace );
		  } 

      if( (enc >= i_C_TOPSPEED) ) {          // エンコーダによりスピード制御 
          
			  fmotor = (i_C_TOPSPEED-enc)*20;
			  rmotor = (i_C_TOPSPEED-enc)*20;
			 
        motor_mode_f( BRAKE, BRAKE );
			  motor_mode_r( BRAKE, BRAKE );
			
			  motor_f( fmotor, fmotor );
        motor_r( rmotor, rmotor );
		 
      }else{
			  motor_mode_f( FREE, FREE );
			  motor_mode_r( FREE, FREE );
				
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }	

      if( cnt1 >= 50 ) {
        cnt1 = 0;
        motor_mode_f( FREE, FREE );
			  motor_mode_r( FREE, FREE );
        pattern = 22;
      }
      break;

    case 22:
      // クロスライン後のトレース、直角検出処理
      motor_st( pwm_trace );

      if( (enc >= i_C_TOPSPEED) ) {          // エンコーダによりスピード制御 
          
			  fmotor = (i_C_TOPSPEED-enc)*20;
			  rmotor = (i_C_TOPSPEED-enc)*20;
			 
        motor_mode_f( BRAKE, BRAKE );
			  motor_mode_r( BRAKE, BRAKE );
			
			  motor_f( fmotor, fmotor );
        motor_r( rmotor, rmotor );
		 
      }else{
			  motor_mode_f( FREE, FREE );
			  motor_mode_r( FREE, FREE );
				
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }	

      if((enc_total - enc_kizyun > 250)){
        if( check_rightline_forC() == 1 ) { // 右クランク
          led_out( 0x6 );
          cnt1 = 0;
          enc_kizyun = enc_total;         // ここを基準とする
          pattern = 31;
          c_cnt++;
          motor_mode_f( FREE, FREE );
			    motor_mode_r( FREE, FREE );
          break;
        }
        if( check_leftline_forC() == 1 ) {  // 左クランク
          led_out( 0x4 );
          cnt1 = 0;
          enc_kizyun = enc_total;         // ここを基準とする
          pattern = 41;
          c_cnt++;
          motor_mode_f( FREE, FREE );
			    motor_mode_r( FREE, FREE );
          break;
        }
      }

      if((enc_total - enc_kizyun > 2000)){//誤動作チェック
        motor_mode_f( FREE, FREE );
			  motor_mode_r( FREE, FREE );

        led_out( 0x0 );
        cnt1 = 0;
        pattern = 11;
      }
      break;

    case 31:
      // 右クランク処理
      camera_mode = 3;//左無視

      set_angle = -6200;             // +で左 -で右にハンドルを切ります 1度あたり48
      motor_st( pwm_kakudo );

      motor_f( 20,  0 );
      motor_r( 15, 5 );

      if((enc_total - enc_kizyun > 150)){// 曲げ終わりチェック
        if(Wide != 0){
          if(8 < Center && Center < 15 && (Wide != 0 && Wide < 16)  ){
            cnt1 = 0;
            enc_kizyun = enc_total;         // ここを基準とする
            pattern = 32;
          }
        }
      }
      break;

    case 32:
      // 少し時間が経つまで待つ

      if(Wide != 0 && -30 < Center && Center < 30 ){
        camera_mode = 3;//左無視

        motor_st( pwm_trace );

        motor_f( 40, 10 );
        motor_r( 25, 5 );

      }else{
        camera_mode = 0;//通常

        set_angle = -6200;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );

        motor_f( 20,  0 );
        motor_r( 15, 5 );
      }

      

      if((enc_total - enc_kizyun > 50)){
        if(Wide != 0){
          if( -15 < Center && Center < 15  ){
            
            cnt1 = 0;
            enc_kizyun = enc_total;         // ここを基準とする
            pattern = 33;
            camera_mode = 0;//通常
          }
        }
      }
      
      break;

    case 33:
      //少し待つ
      motor_st( pwm_trace );

      if( enc >= i_TOPSPEED ) { // エンコーダによりスピード制御   
			  fmotor=(i_TOPSPEED-enc)*10;
			  motor_f( fmotor, fmotor);
        motor_r( fmotor, fmotor );

      }else{
			  motor_f( 100, 100 );
        motor_r( 70, 70 );
		  }

      if((enc_total - enc_kizyun > 100)){
        if(Wide != 0){
          if( -1000 < ang && ang < 1000  ){
            
            cnt1 = 0;
            enc_kizyun = enc_total;         // ここを基準とする
            led_out( 0x0 );
            pattern = 11;
          }
        }
      }

      break;

    case 41:
      // 左クランク処理
      camera_mode = 2;//右無視

      set_angle = 6200;             // +で左 -で右にハンドルを切ります 1度あたり48
      motor_st( pwm_kakudo );

      motor_f( 0,  20 );
      motor_r(  5, 15 );

      if((enc_total - enc_kizyun > 150)){// 曲げ終わりチェック
        if(Wide != 0){
          if(-15 < Center && Center < -8 && (Wide != 0 && Wide < 16)  ){
            cnt1 = 0;
            enc_kizyun = enc_total;         // ここを基準とする
            pattern = 42;
          }
        }
      }
      break;

    case 42:
      // 少し時間が経つまで待つ
      
      if(Wide != 0 && -30 < Center && Center < 30 ){
        camera_mode = 2;//右無視

        motor_st( pwm_trace );

        motor_f( 10, 40 );
        motor_r(  5, 25 );
      }else{
        camera_mode = 0;//通常

        set_angle = 6200;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );

        motor_f(  0,  20 );
        motor_r(  5, 15 );
      }

      if((enc_total - enc_kizyun > 50)){
        if(Wide != 0){
          if( -15 < Center && Center < 15  ){
            
            cnt1 = 0;
            enc_kizyun = enc_total;         // ここを基準とする
            pattern = 43;
            camera_mode = 0;//通常
          }
        }
      }
      break;
    
    case 43:
      //少し待つ
      motor_st( pwm_trace );

      if( enc >= i_TOPSPEED ) { // エンコーダによりスピード制御   
			  fmotor=(i_TOPSPEED-enc)*10;
			  motor_f( fmotor, fmotor);
        motor_r( fmotor, fmotor );

      }else{
			  motor_f( 100, 100 );
        motor_r( 70, 70 );
		  }

      if((enc_total - enc_kizyun > 100)){
        if(Wide != 0){
          if( -1000 < ang && ang < 1000  ){
            
            cnt1 = 0;
            enc_kizyun = enc_total;         // ここを基準とする
            led_out( 0x0 );
            pattern = 11;
          }
        }
      }

      break;

    case 51:
      // 左レーンチェンジ　左ハーフラインを通り過ぎるまで待つ
      set_angle = 0;             // +で左 -で右にハンドルを切ります 1度あたり48
      motor_st( pwm_kakudo );

      led_out( 0x5 );

      if(enc > i_H_TOPSPEED ){
        x=(i_H_TOPSPEED-enc)*15;
			  r=(i_H_TOPSPEED-enc)*5;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }

      if((enc_total - enc_kizyun > 100)){
        pattern = 52;
        cnt1 = 0;
        enc_kizyun = enc_total;         // ここを基準とする
        break;
      }

      //if( check_crossline() == 1 || check_rightline() == 1) {    // クロスラインチェック
      if( check_crossline() == 1) {    // クロスラインチェック
        cnt1 = 0;
        pattern = 21;
      }
      break;

    case 52:
      // 左レーンチェンジ　中心線がなくなるまで進む
      motor_st( pwm_trace );

      if(enc > i_H_TOPSPEED ){
        x=(i_H_TOPSPEED-enc)*15;
			  r=(i_H_TOPSPEED-enc)*5;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }
      
      if((Wide == 0 && Wide_old == 0) && (enc_total - enc_kizyun > 250) ){
        pattern = 53;
        cnt1 = 0;
        enc_kizyun = enc_total;         // ここを基準とする
      }

      if(enc_total - enc_kizyun > 1500){//誤動作チェック
        pattern = 11;
        cnt1 = 0;
      }
      break;

    case 53:
      // 左レーンチェンジ　新しい中心線が見つかるまで曲げる
      led_out( 0x1 );
      camera_mode = 2;//右無視

      set_angle = 4600;             // +で左 -で右にハンドルを切ります 1度あたり48
      motor_st( pwm_kakudo );

      if(enc > i_H_TOPSPEED2 ){
        x=(i_H_TOPSPEED2-enc)*10;
			  r=(i_H_TOPSPEED-enc)*10;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 0, 50 );
        motor_r( -15, 20 );
      }

      if(enc_total - enc_kizyun > 100){
        if((-50 < Center)&&(Center < -10) && Wide != 0 ) { 
          pattern = 54;
          cnt1 = 0;
          camera_mode = 0;//通常
          enc_kizyun = enc_total;         // ここを基準とする
        }
      }

      break;

    case 54:
      // 左レーンチェンジ　
      led_out( 0x6 );
      if((Center == 0)&&(Wide == 0)){ //インに落ちそう
				set_angle = 3000;             // +で左 -で右にハンドルを切ります 1度あたり48
			
      }else{
				set_angle = 2600;             // +で左 -で右にハンドルを切ります 1度あたり48
      }
      motor_st( pwm_kakudo );

      if(enc > i_H_TOPSPEED2 ){
        x=(i_H_TOPSPEED2-enc)*10;
			  r=(i_H_TOPSPEED-enc)*10;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 100, 100 );
        motor_r( 60, 60 );
      }

      if(13 < Center && Wide != 0  ) {//曲げ終わりチェック
        pattern = 55;
        cnt1 = 0;
        enc_kizyun = enc_total;         // ここを基準とする
      }
      break;

    case 55:
      // 左レーンチェンジ　安定するまで新しい中心線をトレース
      camera_mode = 3;//左無視

      led_out( 0x2 );
      if(Wide != 0 && -10 < Center && Center < 30 ){
        motor_st( pwm_trace );

        if(enc > i_H_TOPSPEED2 ){
          x=(i_H_TOPSPEED2-enc)*10;
          r=(i_H_TOPSPEED-enc)*10;
        
          motor_f( x, x );
          motor_r( r, r );
        }else{
          motor_f( 100, 30 );
          motor_r( 90, 0 );
        }
      }else{
        set_angle = -3000;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );

        if(enc > i_H_TOPSPEED2 ){
          x=(i_H_TOPSPEED2-enc)*10;
          r=(i_H_TOPSPEED-enc)*10;
        
          motor_f( x, x );
          motor_r( r, r );
        }else{
          motor_f( 60, 10 );
          motor_r( 30, 0 );
        }
      }
      
      

      if(enc_total - enc_kizyun > 50){
        if((-20 < Center)&&(Center < 15) && (Wide != 0 && Wide < 20) ) { 
          pattern = 11;
          camera_mode = 0;//通常
          cnt1 = 0;
          enc_kizyun = enc_total;         // ここを基準とする
          led_out( 0x0 );
        }
      }

      break;

     case 61:
      // 右レーンチェンジ　右ハーフラインを通り過ぎるまで待つ
      set_angle = 0 * 48;             // +で左 -で右にハンドルを切ります 1度あたり48
      motor_st( pwm_kakudo );

      led_out( 0x5 );

      if(enc > i_H_TOPSPEED ){
        x=(i_H_TOPSPEED-enc)*15;
			  r=(i_H_TOPSPEED-enc)*5;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }
     
      //if( check_crossline() == 1 || check_leftline() == 1) {    // クロスラインチェック
      if( check_crossline() == 1 ) {    // クロスラインチェック
        cnt1 = 0;
        pattern = 21;
        break;
      }
       
      if((enc_total - enc_kizyun > 100)){
        pattern = 62;
        cnt1 = 0;
        enc_kizyun = enc_total;         // ここを基準とする
      }
      break;

    case 62:
      // 右レーンチェンジ　中心線がなくなるまで進む
      motor_st( pwm_trace );

      if(enc > i_H_TOPSPEED ){
        x=(i_H_TOPSPEED-enc)*15;
			  r=(i_H_TOPSPEED-enc)*5;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }
      
      if((Wide == 0 && Wide_old == 0) && (enc_total - enc_kizyun > 250) ){
        pattern = 63;
        cnt1 = 0;
        enc_kizyun = enc_total;         // ここを基準とする
      }

      if(enc_total - enc_kizyun > 1500){//誤動作チェック
        pattern = 11;
        cnt1 = 0;
      }
      break;

    case 63:
      // 右レーンチェンジ　新しい中心線が見つかるまで曲げる
      led_out( 0x1 );
      camera_mode = 3;//左無視

      set_angle = -4600;             // +で左 -で右にハンドルを切ります 1度あたり48
      motor_st( pwm_kakudo );

      if(enc > i_H_TOPSPEED2 ){
        x=(i_H_TOPSPEED2-enc)*10;
			  r=(i_H_TOPSPEED-enc)*10;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 50, 0 );
        motor_r( 20, -15 );
      }

      if(enc_total - enc_kizyun > 100){
        if((10 < Center)&&(Center < 50) && Wide != 0 ) { 
          pattern = 64;
          cnt1 = 0;
          camera_mode = 0;//通常
          enc_kizyun = enc_total;         // ここを基準とする
        }
      }

      break;

    case 64:
      // 右レーンチェンジ　
      led_out( 0x6 );
      if((Center == 0)&&(Wide == 0)){ //インに落ちそう
				set_angle = -3000;             // +で左 -で右にハンドルを切ります 1度あたり48
			
      }else{
				set_angle = -2600;             // +で左 -で右にハンドルを切ります 1度あたり48
      }
      motor_st( pwm_kakudo );

      if(enc > i_H_TOPSPEED2 ){
        x=(i_H_TOPSPEED2-enc)*10;
			  r=(i_H_TOPSPEED-enc)*10;
			
			  motor_f( x, x );
        motor_r( r, r );
      }else{
        motor_f( 100, 100 );
        motor_r( 60, 60 );
      }

      if(Center < -13 && Wide != 0  ) {//曲げ終わりチェック
        pattern = 65;
        cnt1 = 0;
        enc_kizyun = enc_total;         // ここを基準とする
      }
      break;

    case 65:
      led_out( 0x2 );
      //右レーンチェンジ　安定するまで新しい中心線をトレース
      camera_mode = 2;//右無視

      if(Wide != 0 && -35 < Center && Center < 10 ){
        motor_st( pwm_trace );

        if(enc > i_H_TOPSPEED2 ){
          x=(i_H_TOPSPEED2-enc)*10;
          r=(i_H_TOPSPEED-enc)*10;
        
          motor_f( x, x );
          motor_r( r, r );
        }else{
          motor_f( 30, 100 );
          motor_r( 0, 90 );
        }
      }else{
        set_angle = 3000;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );

        if(enc > i_H_TOPSPEED2 ){
          x=(i_H_TOPSPEED2-enc)*10;
          r=(i_H_TOPSPEED-enc)*10;
        
          motor_f( x, x );
          motor_r( r, r );
        }else{
          motor_f( 10, 60 );
          motor_r( 0, 30 );
        }
      }
      
      if(enc_total - enc_kizyun > 50){
        if((-15 < Center)&&(Center < 20) && (Wide != 0 && Wide < 20) ) { 
          pattern = 11;
          camera_mode = 0;//通常
          cnt1 = 0;
          enc_kizyun = enc_total;         // ここを基準とする
          led_out( 0x0 );
        }
      }

      break;

    case 71://白黒反転区間 クロスライン通過処理
      led_out( 0x7 );

      // クロスライン通過処理
      if(Wide > 20 || Center < -20 || Center > 20 ){//クロスラインが見えているとき
			  set_angle = 0;             // +で左 -で右にハンドルを切ります 1度あたり48
        motor_st( pwm_kakudo );
		  }else{
			  motor_st( pwm_trace );
		  } 

      if( (enc >= i_TOPSPEED) ) {          // エンコーダによりスピード制御 
        motor_f( 0, 0 );
        motor_r( 0, 0 );
		 
      }else{
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }	

      if( cnt1 >= 50 ) {
        cnt1 = 0;
        camera_mode = 4;//白黒反転モード
        pattern = 72;
      }
      break;

    case 72://白黒反転区間
      camera_mode = 4;//白黒反転モード

      motor_st( pwm_trace );

      if( (enc >= i_TOPSPEED) ) {          // エンコーダによりスピード制御 
			  motor_f( 0, 0 );
        motor_r( 0, 0 );
		 
      }else{
        motor_f( 100, 100 );
        motor_r( 100, 100 );
      }	

      if(run_mode != 0){
        if((enc_total - enc_kizyun > WB_hanten_Len[run_mode-1][c_cnt])){//通常トレースに戻る
    
          led_out( 0x0 );
          cnt1 = 0;
          camera_mode = 0;//通常モード
          pattern = 11;

          c_cnt++;
        }
      }else{
        if((enc_total - enc_kizyun > 1000){//通常トレースに戻る
    
          led_out( 0x0 );
          cnt1 = 0;
          camera_mode = 0;//通常モード
          pattern = 11;

          c_cnt++;
        }
      }
      break;


 

    case 1001:
      // 停止処理
      motor_st( pwm_trace );
      motor_f( 0, 0 );
      motor_r( 0, 0 );
      led_out( 0x0 );
      pattern = 1002;
      cnt1 = 0;
      break;

    case 1002:
      motor_st( pwm_trace );
      if( enc <= 5 ) {
        motor_st( 0 );
        pattern = 1003;
        sp.setSpPattern( 0xf0f0 );
        log_st = LOG_END;
        cnt1 = 0;
        break;
      }
      break;

    case 1003:
      if( 1 <= enc ) {
        motor_st( pwm_trace );
      }else{
      	motor_st( 0 );
		    pattern = 1004;
	    }
      break;
	  case 1004:
	 	  break;


    default:
      break;
  }

}

///*****************************************************************
// アナログセンサ基板TypeSのデジタルセンサ値読み込み
// 引数　 なし
// 戻り値 左端、左中、右中、右端のデジタルセンサ 0:黒 1:白
///*****************************************************************
unsigned char sensor_inp( void )
{
  unsigned char c;

  c  = (!R_PORT0->PIDR_b.PIDR12) << 3;
  c |= (!R_PORT0->PIDR_b.PIDR11) << 2;
  c |= (!R_PORT0->PIDR_b.PIDR10) << 1;
  c |= (!R_PORT0->PIDR_b.PIDR8 ) << 0;

  return c;
}

///*****************************************************************
// アナログセンサ基板TypeSの中心デジタルセンサ読み込み
// 引数　 なし
// 戻り値 中心デジタルセンサ 0:黒 1:白
///*****************************************************************
unsigned char center_inp( void )
{
  unsigned char sensor = (!R_PORT0->PIDR_b.PIDR5 );

  return sensor;
}

///*****************************************************************
// アナログセンサ基板TypeSのスタートバー検出センサ読み込み
// 引数　 なし
// 戻り値 0:スタートバーなし 1:スタートバーあり
///*****************************************************************
unsigned char startbar_get( void )
{
  //unsigned char sensor = (!R_PORT0->PIDR_b.PIDR4 );
  //return sensor;

  //if(tsl1401_Wide > 40)return 1;

  if(90 < IR_R)return 1;
  return 0;
  
}

///*****************************************************************
// マイコンボード上のディップスイッチ(2bit)値読み込み
// 引数　 なし
// 戻り値 スイッチ値 0～3
///*****************************************************************
unsigned char dipsw_get( void )
{
  unsigned char sw = ( !(R_PORT3->PIDR_b.PIDR6) << 1 ) + ( !(R_PORT3->PIDR_b.PIDR7) );

  return sw;
}

///*****************************************************************
// プッシュスイッチ値読み込み
// 引数　 なし
// 戻り値 スイッチ値 0:OFF 1:ON
///*****************************************************************
unsigned char pushsw_get( void )
{
  unsigned char sw = !(R_PORT7->PIDR_b.PIDR8);

  return sw;
}

///*****************************************************************
// CN4の状態読み込み
// 引数　 なし
// 戻り値 0～15
///*****************************************************************
unsigned char get_cn4( void )
{
  unsigned char c;

  c  = (R_PORT0->PIDR_b.PIDR13) << 3;
  c |= (R_PORT0->PIDR_b.PIDR15) << 2;
  c |= (R_PORT5->PIDR_b.PIDR5)  << 1;
  c |= (R_PORT5->PIDR_b.PIDR4)  << 0;

  return c;
}

///*****************************************************************
// フルカラーLEDの制御(LED基板D2～D7にを取り付けてください)
// 引数　 3個のLED制御 0:OFF 1:ON  bit2:赤 bit1:緑 bit0:青
// 戻り値 なし
///*****************************************************************
void led_out( unsigned char led )
{
  R_PORT1->PODR_b.PODR7 = ( (led & 0x4) != 0 );  // 式が真なら1、偽なら0の値を持つ
  R_PORT1->PODR_b.PODR3 = ( (led & 0x2) != 0 );
  R_PORT1->PODR_b.PODR2 = ( (led & 0x1) != 0 );
}

///*****************************************************************
// マイコン搭載のD13 LEDの制御
// 引数　 0:OFF 1:ON
// 戻り値 なし
///*****************************************************************
void led_out_m( unsigned char led )
{
  R_PORT1->PODR_b.PODR11 = ( led == 0 );  // 式が真なら1、偽なら0の値を持つ
}

///*****************************************************************
// 後輪の速度制御 ディップスイッチには関係しないmotor関数
// 引数　 左モータ:-100～100 , 右モータ:-100～100
//        0で停止、100で正転100%、-100で逆転100%
// 戻り値 なし
///*****************************************************************
void motor_r( int accele_l, int accele_r )
{
  if(100 < accele_l )accele_l = 100;
  if(accele_l < -100)accele_l = -100;
  if(100 < accele_r )accele_r = 100;
  if(accele_r < -100)accele_r = -100;
  log_raw.lr = accele_l;
  log_raw.rr = accele_r;

  if( df_debug != 0 ) {   // デバッグモードならモータ0%
    accele_l = 0;
    accele_r = 0;
  }

  // 左モータ制御
  if( accele_l > 0 ) {
    R_PORT1->PODR_b.PODR14 = 0;
    accele_l = (long)(MOTOR_CYCLE + 1) * accele_l / 100;
    GTIOC4A = accele_l;
  } else if( accele_l < 0 ) {
    R_PORT1->PODR_b.PODR14 = 1;
    accele_l = (long)(MOTOR_CYCLE + 1) * (-accele_l) / 100;
    GTIOC4A = accele_l;
  } else {  // 0%
    GTIOC4A = 0;
  }

  // 右モータ制御
  if( accele_r > 0 ) {
    R_PORT6->PODR_b.PODR1 = 0;
    accele_r = (long)(MOTOR_CYCLE + 1) * accele_r / 100;
    GTIOC4B = accele_r;
  } else if( accele_r < 0 ) {
    R_PORT6->PODR_b.PODR1 = 1;
    accele_r = (long)(MOTOR_CYCLE + 1) * (-accele_r) / 100;
    GTIOC4B = accele_r;
  } else {  // 0%
    GTIOC4B = 0;
  }
}


///*****************************************************************
// ディップスイッチには関係しないmotor関数
// 引数　 左モータ:-100～100 , 右モータ:-100～100
//        0で停止、100で正転100%、-100で逆転100%
// 戻り値 なし
///*****************************************************************
void motor_f( int accele_l, int accele_r )
{
  if(100 < accele_l )accele_l = 100;
  if(accele_l < -100)accele_l = -100;
  if(100 < accele_r )accele_r = 100;
  if(accele_r < -100)accele_r = -100;

  log_raw.lf = accele_l;
  log_raw.rf = accele_r;

  if( df_debug != 0 ) {   // デバッグモードならモータ0%
    accele_l = 0;
    accele_r = 0;
  }

  // 左モータ制御
  if( accele_l > 0 ) {
    R_PORT5->PODR_b.PODR0 = 0;
    accele_l = (long)(MOTOR_CYCLE + 1) * accele_l / 100;
    GTIOC5B = accele_l;
  } else if( accele_l < 0 ) {
    R_PORT5->PODR_b.PODR0 = 1;
    accele_l = (long)(MOTOR_CYCLE + 1) * (-accele_l) / 100;
    GTIOC5B = accele_l;
  } else {
    GTIOC5B = 0;
  }

  // 右モータ制御
  if( accele_r > 0 ) {
    R_PORT5->PODR_b.PODR1 = 0;
    accele_r = (long)(MOTOR_CYCLE + 1) * accele_r / 100;
    GTIOC5A = accele_r;
  } else if( accele_r < 0 ) {
    R_PORT5->PODR_b.PODR1 = 1;
    accele_r = (long)(MOTOR_CYCLE + 1) * (-accele_r) / 100;
    GTIOC5A = accele_r;
  } else {
    GTIOC5A = 0;
  }
}

///*****************************************************************
// 後モータ停止動作（ブレーキ、フリー）
// 引数　 左モータ:FREE or BRAKE , 右モータ:FREE or BRAKE
// 戻り値 なし
///*****************************************************************
void motor_mode_r( int mode_l, int mode_r )
{
  if( mode_l != 0 ) {
    R_PORT4->PODR_b.PODR11 = 1;
  } else {
    R_PORT4->PODR_b.PODR11 = 0;
  }
  if( mode_r != 0 ) {
    R_PORT2->PODR_b.PODR6 = 1;
  } else {
    R_PORT2->PODR_b.PODR6 = 0;
  }
}

///*****************************************************************
// 前モータ停止動作（ブレーキ、フリー）
// 引数　 左モータ:FREE or BRAKE , 右モータ:FREE or BRAKE
// 戻り値 なし
///*****************************************************************
void motor_mode_f( int mode_l, int mode_r )
{
  if( mode_l != 0 ) {
    R_PORT4->PODR_b.PODR9 = 1;
  } else {
    R_PORT4->PODR_b.PODR9 = 0;
  }
  if( mode_r != 0 ) {
    R_PORT4->PODR_b.PODR10 = 1;
  } else {
    R_PORT4->PODR_b.PODR10 = 0;
  }
}

///*****************************************************************
// ステアリングモータ制御(旧名称servoPwmOut)
// 引数　 ステアリングモータPWM：-100～100
//        0で停止、100で正転100%、-100で逆転100%
// 戻り値 なし
///*****************************************************************
void motor_st( int pwm )
{
  //int i = getServoAngle(); 使用禁止　連続でAD変換すると値がおかしくなる
  int i = ang;//1ms割り込みで取得した値を再利用すること

  // ボリューム値により左リミット制御
  if( i >= 7100 && pattern >= 11 ) {
    if( pwm < -10 ) pwm = 0;
  }
  // ボリューム値により右リミット制御
  if( i <= -7100 && pattern >= 11 ) {
    if( pwm >  10 ) pwm = 0;
  }

  if( pwm >  100 ) pwm =  100;            // 上限チェック
  if( pwm < -100 ) pwm = -100;            // 下限チェック

  log_raw.st = pwm;                     // ログ用データの保存

  pwm = -pwm;//ステアリングの配線向きが違ったのでソフトで反転

  if( pwm > 0 ) {
    R_PORT6->PODR_b.PODR0 = 0;
    pwm = (long)(MOTOR_CYCLE + 1) * pwm / 100;
    GTIOC7A = pwm;
  } else if( pwm < 0 ) {
    R_PORT6->PODR_b.PODR0 = 1;
    pwm = (long)(MOTOR_CYCLE + 1) * (-pwm) / 100;
    GTIOC7A = pwm;
  } else {
    GTIOC7A = 0;
  }
}

//**********************************************************************
// クロスライン検出処理
// 引数　 なし
// 戻り値 0:クロスラインなし 1:あり
//**********************************************************************
int check_crossline( void )
{
    int ret = 0;

    if( (Wide > 50) || ((Wide >= 32) && (-7 < Center ) && (Center < 7))  ){
		  ret = 1;			/* クロスライン発見 */
	  }
    return ret;
}

//**********************************************************************
// 右ハーフライン検出処理
// 引数　 なし
// 戻り値 0:右ハーフラインなし 1:あり
//**********************************************************************
int check_rightline( void )
{
    int ret = 0;

    if(28 < Wide && Wide < 45){
		  if(Center > 5){//センター右寄り
			  ret = 1;
		  }
	  }

    if(25 < Wide && Wide < 45){
		  if(Center > 7){//センター右寄り
			  ret = 1;
		  }
	  }
    return ret;
}

//**********************************************************************
// 左ハーフライン検出処理
// 引数　 なし
// 戻り値 0:左ハーフラインなし 1:あり
//**********************************************************************
int check_leftline( void )
{
    int ret = 0;

    if(28 < Wide && Wide < 45){
		  if(Center < -5){//センター左寄り
			  ret = 1;
		  }
	  }

    if(25 < Wide && Wide < 45){
		  if(Center < -7){//センター左寄り
			  ret = 1;
		  }
	  }
    return ret;
}

//**********************************************************************
// 右ハーフライン検出処理  クランク用
// 引数　 なし
// 戻り値 0:右ハーフラインなし 1:あり
//**********************************************************************
int check_rightline_forC( void )
{
    int ret = 0;

    if(Wide > 25){
		  if(Center > 1){//センター右寄り
			  ret = 1;
		  }
	  }
    return ret;
}

//**********************************************************************
// 左ハーフライン検出処理　クランク用
// 引数　 なし
// 戻り値 0:左ハーフラインなし 1:あり
//**********************************************************************
int check_leftline_forC( void )
{
    int ret = 0;

    if(Wide > 25){
		  if(Center < -1){//センター右寄り
			  ret = 1;
		  }
	  }
    return ret;
}

//**********************************************************************
// ステアリング角度取得
// 引数　 なし
// 戻り値 ハンドル角度のA/D値
//**********************************************************************
int getServoAngle( void )
{
  return( (int)AD_023 - angle0_ad );
}

//**********************************************************************
// 坂角度取得
// 引数　 なし
// 戻り値 坂角度のA/D値
//**********************************************************************
int getSakaAngle( void )
{
  static int i_angle_x = 0;				/* ジャイロセンサーの値	*/
  static int i_pre_angle_x[2] = {0};		/* ジャイロセンサーの過去の値	*/

  i_pre_angle_x[0] = i_pre_angle_x[1];
	i_pre_angle_x[1] = i_angle_x;
	
	i_angle_x = (i_angle_x * 85/100) + (AD_008 * 15/100);
	
	if(((i_pre_angle_x[0] < i_pre_angle_x[1]) && (i_pre_angle_x[1] < i_angle_x))  || ((i_angle_x < i_pre_angle_x[1]) && (i_pre_angle_x[1] < i_pre_angle_x[0])))
		i_angle_x = i_pre_angle_x[1];
		
	else if(((i_pre_angle_x[1] < i_pre_angle_x[0]) && (i_pre_angle_x[0] < i_angle_x))  || ((i_angle_x < i_pre_angle_x[0]) && (i_pre_angle_x[0] < i_pre_angle_x[1])))
		i_angle_x = i_pre_angle_x[0];

  return i_angle_x;         // 坂のA/D値
}


//**********************************************************************
// ステアリングモータ PD制御
// 引数　 なし
// 戻り値 グローバル変数 pwm_trace に代入
//**********************************************************************
void servoControl( void )
{
    static int Center_before = 0;         // 前回のアナログセンサ値
    int ret;
    float work_p, work_d;

    // ステアリングモータ用PWM値計算
    work_p = df_p * (Center + i_Center_offset);                   // 比例
    work_d = df_d * (Center_before - (Center + i_Center_offset) );  // 微分(目安はPの5～10倍)
    ret = (int)(work_p - work_d);

    // PWMの上限、下限の設定
    if( ret >  100 ) {
        ret =  100;
    }
    if( ret < -100 ) {
        ret = -100;
    }
    pwm_trace = ret;

    Center_before = (Center + i_Center_offset);                 // 次回はこの値が1ms前の値となる
}

//**********************************************************************
// ステアリングモータ PD制御 赤外線センサー用
// 引数　 なし
// 戻り値 グローバル変数 pwm_trace_IR に代入
//**********************************************************************
void servoControl_IR( void )
{
    static int IR_before = 0;         // 前回のアナログセンサ値
    int ret;
    float work_p, work_d;

    // ステアリングモータ用PWM値計算
    work_p = df_p_IR * (IR_sa);                   // 比例
    work_d = df_d_IR * (IR_before - (IR_sa) );  // 微分(目安はPの5～10倍)
    ret = (int)(work_p - work_d);

    // PWMの上限、下限の設定
    if( ret >  100 ) {
        ret =  100;
    }
    if( ret < -100 ) {
        ret = -100;
    }
    pwm_trace_IR = ret;

    IR_before = IR_sa;                 // 次回はこの値が1ms前の値となる
}

//**********************************************************************
// ステアリングモータ 角度のPD制御
// 引数　 なし
// 戻り値 グローバル変数 pwm_kakudo に代入
//**********************************************************************
void servoControl2( void )
{
  static int  angle_before;
  float work_p, work_d, kp, kd;

  kp = 0.625;                           // 比例定数
  kd = 3.125;                           // 微分定数(目安はPの5～10倍)

  // ステアリングモータ用PWM値計算
  work_p = kp * ( ang - set_angle );    // 比例
  work_d = kd * ( angle_before - ang ); // 微分
  int ret = work_p - work_d;

  // PWMの上限、下限の設定
  if( ret >  100 ) {
      ret =  100;
  }
  if( ret < -100 ) {
      ret = -100;
  }
  pwm_kakudo = ret;

  angle_before = ang;                   // 次回はこの値が1ms前の値となる
}

//**********************************************************************
// 外輪のPWMから、内輪のPWMを割り出す　ハンドル角度は現在の値を使用
// 引数　 外輪PWM
// 戻り値 内輪PWM
//**********************************************************************
int diff( int pwm )
{
  int i  = ang / 48;        // 1度あたりの増分で割る
  if( i <  0 ) {
    i = -i;
  }
  if( i > 45 ) {
    i = 45;
  }

  int ret = revolution_difference[i] * pwm / 100;

  return ret;
}


//**********************************************************************
// char型データの値をlong型変数に2進数で変換
// 引数　 unsigned char 変換元の8bitデータ
// 戻り値 unsigned long 変換先の変数(0～11111111) ※0か1しかありません
//**********************************************************************
unsigned long convertBCD_CharToLong( unsigned char hex )
{
  unsigned long ret = 0;

  for( int i=0; i<8; i++ ) {
    ret *= 10;
    if( (hex & 0x80) != 0 ) {
      ret += 1;
    }
    hex <<= 1;
  }

  return ret;
}

//**********************************************************************
// モジュール名 getCompileYear
// 処理概要     コンパイルした時の年を取得
// 引数　       なし
// 戻り値       年
//**********************************************************************
int getCompileYear( const char *p )
{
  int i = atoi( p + 7 );

  if( i < 1980 || i > 2107 ) {
    i = 2024;
  }

  return i;
}

//**********************************************************************
// モジュール名 getCompileMonth
// 処理概要     コンパイルした時の月を取得
// 引数　       なし
// 戻り値       月
//**********************************************************************
int getCompileMonth( const char *p )
{
  const char monthStr[] = { "JanFebMarAprMayJunJulAugSepOctNovDec" };

  for( int i=0; i<12; i++ ) {
    int r = strncmp( monthStr + i * 3, p, 3 );
    if( r == 0 ) {
      return i + 1;
    }
  }

  return 1;
}

//**********************************************************************
// モジュール名 getCompileDay
// 処理概要     コンパイルした時の日を取得
// 引数　       なし
// 戻り値       日
//**********************************************************************
int getCompileDay( const char *p )
{
  int i = atoi( p + 4 );

  if( i < 1 || i > 31 ) {
    i = 1;
  }

  return i;
}

//**********************************************************************
// モジュール名 getCompileHour
// 処理概要     コンパイルした時の時を取得
// 引数　       なし
// 戻り値       時
//**********************************************************************
int getCompileHour( const char *p )
{
  int i = atoi( p );

  if( i < 0 || i > 23 ) {
    i = 0;
  }

  return i;
}

//**********************************************************************
// モジュール名 getCompilerMinute
// 処理概要     コンパイルした時の分を取得
// 引数　       なし
// 戻り値       分
//**********************************************************************
int getCompilerMinute( const char *p )
{
  int i = atoi( p + 3 );

  if( i < 0 || i > 59 ) {
    i = 0;
  }

  return i;
}

//**********************************************************************
// モジュール名 getCompilerSecond
// 処理概要     コンパイルした時の秒を取得
// 引数　       なし
// 戻り値       秒
//**********************************************************************
int getCompilerSecond( const char *p )
{
  int i = atoi( p + 6 );

  if( i < 0 || i > 59 ) {
    i = 0;
  }

  return i;
}

//**********************************************************************
// microSD.close時に、ファイルの日付・時刻を設定
//**********************************************************************
void set_microSD_dateTime( uint16_t* date, uint16_t* time )
{
  // FAT_DATEマクロでフィールドを埋めて日付を返す
  *date = FAT_DATE( (uint16_t)getCompileYear( C_DATE ),
                    (uint8_t)getCompileMonth( C_DATE ),
                    (uint8_t)getCompileDay( C_DATE ) );

  // FAT_TIMEマクロでフィールドを埋めて時間を返す
  *time = FAT_TIME( getCompileHour( C_TIME ),
                    getCompilerMinute( C_TIME ),
                    getCompilerSecond( C_TIME ) );
}











//以下カメラ処理用 ///////////////////////////////////////////////////////////////////////////////

//**********************************************************************
// tsl1401 （走行用割り込みより優先度　高い）
//**********************************************************************
void GPTCallback(timer_callback_args_t __attribute((unused)) * p_args){

  if( f_setup_end != 0 ) {  // セットアップ実行中ではない
    tsl1401();
  }

  // usをGPTカウント値に変換
  uint32_t counts =
        (uint32_t)((uint64_t)gpt_timer.get_freq_hz()
                   * tsl1401_EXtime / 1000000ULL);

  // 次の周期を設定
  gpt_timer.set_period(counts);
  
}

void tsl1401(){
 
  switch(camera_mode){
			case 0://通常モード
      case 4://白黒反転モード
        ImageCapture(TSL1401_LineStart,TSL1401_LineStop);			//イメージキャプチャー
	      binarization(TSL1401_LineStart,TSL1401_LineStop); 		//２値化
	      WhiteLineWide(TSL1401_LineStart,TSL1401_LineStop);		//白ラインの測定

        break;

      case 1://坂モード
				ImageCapture(TSL1401_LineStartSaka,TSL1401_LineStopSaka);			//イメージキャプチャー
				binarization(TSL1401_LineStartSaka,TSL1401_LineStopSaka); 		//２値化
				WhiteLineWide(TSL1401_LineStartSaka,TSL1401_LineStopSaka);		//白ラインの測定
				
				break;
				
			case 2://右無視

				ImageCapture(TSL1401_LineStartNonR,TSL1401_LineStopNonR);			//イメージキャプチャー	
				binarization(TSL1401_LineStartNonR,TSL1401_LineStopNonR); 		//２値化
				WhiteLineWide(TSL1401_LineStartNonR,TSL1401_LineStopNonR);		//白ラインの測定
				
				break;
				
			case 3://左無視
        ImageCapture(TSL1401_LineStartNonL,TSL1401_LineStopNonL);			//イメージキャプチャー
				binarization(TSL1401_LineStartNonL,TSL1401_LineStopNonL); 		//２値化
				WhiteLineWide(TSL1401_LineStartNonL,TSL1401_LineStopNonL);		//白ラインの測定
			
				break;
  }
  expose();//露光時間調整

  tsl1401_Center_lasttime = tsl1401_Center64;//過去の値を保存

}

 /************************************************************************/
/* 露光時間調整                                                   */
/************************************************************************/
void expose( void ){
  if(IR_calib_flag == 0){//電源を入れた直後
    if(TSL1401_TARGET + 10 < tsl1401_Max2){
      tsl1401_EXtime -= 1;
      if(tsl1401_EXtime < 0)tsl1401_EXtime = 0;

    }else if (tsl1401_Max2 < TSL1401_TARGET - 10){
      tsl1401_EXtime += 1;
    }

    if(tsl1401_EXtime < 1200)tsl1401_EXtime = 1200;   //1200usより短くしない
    if(2500 < tsl1401_EXtime)tsl1401_EXtime = 2500; //3000usより長くしない

  }else{
    if(tsl1401_Wide != 0 && tsl1401_Wide < 40){//前黒、全白ではないとき露光時間を調整する
      if(TSL1401_TARGET + 100 < tsl1401_Max2){//かなり明るい
        tsl1401_EXtime -= 100;
      
      }else if(TSL1401_TARGET + 50 < tsl1401_Max2){//明るい
        tsl1401_EXtime -= 10;
        
      }else if(TSL1401_TARGET + 10 < tsl1401_Max2){//少し明るい
        tsl1401_EXtime -= 1;
    
      }else if (tsl1401_Max2 < TSL1401_TARGET - 100){//かなり暗い
        tsl1401_EXtime += 100;
      
      }else if (tsl1401_Max2 < TSL1401_TARGET - 50){//暗い
        tsl1401_EXtime += 10;
       
      }else if (tsl1401_Max2 < TSL1401_TARGET - 10){//少し暗い
        tsl1401_EXtime += 1; 
      }

      if(tsl1401_EXtime < 1200)tsl1401_EXtime = 1200;   //1200usより短くしない
      if(2500 < tsl1401_EXtime)tsl1401_EXtime = 2500; //3000usより長くしない

    }
  }
}


 /************************************************************************/
/* イメージキャプチャ                                                   */
/************************************************************************/
void ImageCapture(int linestart, int linestop){	 
	
  unsigned char i;

	tsl1401_Max = 0;
	tsl1401_Max2 = 0;

	tsl1401_Min = 40900;
  tsl1401_Min2 = 40900;

	TSL1401_SI_HIGH;
	TSL1401_CLK_HIGH;
	TSL1401_SI_LOW;
	ImageData[0] = 0;
	TSL1401_CLK_LOW;
	for(i = 1; i < TSL1401_LineStart; i++) {		
		TSL1401_CLK_HIGH;	
    //メモ　処理高速化のためR8Cでは不要なAD変換はしていなかったがRAでは実施
    //      マイコンの性能が良いので CLK_HIGH と　CLK_LOW　の間に待ち時間が必要  ない場合数回に一回謎の値になる
    do{
		  ImageData[i] = AD_002 ;
      for(int cnt = 0; cnt < 2; cnt++)asm("nop");
    }while(ImageData[i] == 0);

		TSL1401_CLK_LOW;
    asm("nop");
	}
	for(i = TSL1401_LineStart; i < linestart; i++) {		
		TSL1401_CLK_HIGH;	
    do{
		  ImageData[i] = AD_002 ;
      for(int cnt = 0; cnt < 2; cnt++)asm("nop");
    }while(ImageData[i] == 0);
		TSL1401_CLK_LOW;
    asm("nop");
	}
	
	for(i = linestart; i <= linestop; i++) {				
		 
		TSL1401_CLK_HIGH;

		do{
		  ImageData[i] = AD_002 ; 
      for(int cnt = 0; cnt < 2; cnt++)asm("nop");
    }while(ImageData[i] == 0);

		TSL1401_CLK_LOW;
    asm("nop");
		
		if(tsl1401_Max2 < ImageData[i]){
			tsl1401_Max2 = ImageData[i];
			
			if(tsl1401_Max < ImageData[i]){
				tsl1401_Max2 = tsl1401_Max;
				tsl1401_Max = ImageData[i];
			}
			
		}
		
    if(tsl1401_Min2 > ImageData[i]){
			tsl1401_Min2 = ImageData[i];

      if(tsl1401_Min > ImageData[i]){
		  	tsl1401_Min2 = tsl1401_Min;
        tsl1401_Min = ImageData[i];
		  }
		}
		
	}
	
	for(i = linestop+1; i <= TSL1401_LineStop; i++) {		
		TSL1401_CLK_HIGH;
		do{
		  ImageData[i] = AD_002 ;
      for(int cnt = 0; cnt < 2; cnt++)asm("nop");
    }while(ImageData[i] == 0);
    
		TSL1401_CLK_LOW;
    asm("nop");
	}
	for(i = TSL1401_LineStop+1; i < 128; i++) {		
		TSL1401_CLK_HIGH;		
    do{
		  ImageData[i] = AD_002 ;
      for(int cnt = 0; cnt < 2; cnt++)asm("nop");
    }while(ImageData[i] == 0);

		TSL1401_CLK_LOW;
    asm("nop");
	}
	
	TSL1401_CLK_HIGH;
	TSL1401_CLK_LOW;
}

/************************************************************************/
/* ２値化                                                               */
/************************************************************************/
void binarization(int linestart, int linestop)
{
	int i,a;
	
	/* 最高値と最低値から間の値を求める */
/*
	a  = ((tsl1401_Max2 + tsl1401_Min2) >> 1);
	tsl1401_Ave = ((a+tsl1401_Min2) >> 1);
	tsl1401_Ave = ((a+tsl1401_Ave) >> 1);
*/
  a  = ((tsl1401_Max2 + tsl1401_Min2) >> 1);
  tsl1401_Ave = ((a+tsl1401_Max2) >> 1);


	/* 黒は０　白は１にする */
	tsl1401_White = 0;					/* 白の数を０にする */
	
  if((camera_mode == 0) && (tsl1401_Min2 > 500) ){
    /* 白が一直線のとき */
      tsl1401_White = 127;
      for(i = linestart ; i <= linestop; i++) {
        BinarizationData[i] = 1;
      }

  }else if((tsl1401_Max2 - tsl1401_Min2 > 200)){ //最大と最小の差があるとき  
    for(i = linestart ; i <= linestop; i++) {
			if( ImageData[i] > tsl1401_Ave ){ //閾値以上
				tsl1401_White++;			
				BinarizationData[i] = 1;
			}else{
				BinarizationData[i] = 0;
			}	
		}

    if((camera_mode == 0) && (tsl1401_White > 19)){//クロスラインの可能性があるので閾値を変更して再判定
      tsl1401_White = 0;
      for(i = linestart ; i <= linestop; i++) {
        if( ImageData[i] > tsl1401_WB_ave ){ //閾値以上(最後にラインが見えたときの閾値)
          tsl1401_White++;			
          BinarizationData[i] = 1;
        }else{
          BinarizationData[i] = 0;
        }	
      }
    }

    if(camera_mode == 4){//白黒反転モードの場合
      if(tsl1401_White > 20){//白が多いので反転区間
        tsl1401_White = 0;
        //白黒反転
        for(i = linestart ; i <= linestop; i++) {
          if(BinarizationData[i] == 0){
            tsl1401_White++;
            BinarizationData[i] = 1;
          }else{
            BinarizationData[i] = 0;
          }
        }
      }
    }

  }else{
    /* 黒が一面のとき */
    for(i = linestart ; i <= linestop; i++) {
			BinarizationData[i] = 0;
		}
	}

	//範囲外は黒に
	for(i = 0; i < linestart; i++){
		BinarizationData[i] = 0;
	}
	for(i = linestop+1; i < 128; i++){
		BinarizationData[i] = 0;
	}
}

/************************************************************************/
/* 白線の幅を測定                                                       */
/************************************************************************/
void WhiteLineWide(int linestart, int linestop)
{
	int t,i;
		
	tsl1401_Lsensor = linestart;
  tsl1401_Rsensor = linestop;
  tsl1401_Wide = 0;
  t = 0;		

	if(tsl1401_Center_lasttime < 64){//ライン左寄り
		for(i = linestart ; i <= linestop; i++) {
			if(t==0){
				if( BinarizationData[i] ){					/* 左から最初の白 */
					tsl1401_Lsensor = i;
					t = 1;
				}
			}else if(t==1){
				if( !BinarizationData[i] ){					/* 左から最初の黒 */			
					tsl1401_Rsensor = i;
					t = 2;
				}
			}
		}
	}else{//ライン右寄り
		for(i = linestop; i >= linestart; i--) {
			if(t==0){
				if( BinarizationData[i] ){					/* 右から最初の白 */
					tsl1401_Rsensor = i;
					t = 1;
				}
			}else if(t==1){
				if( !BinarizationData[i] ){					/* 右から最初の黒 */			
					tsl1401_Lsensor = i;
					t = 2;
				}
			}
		}	
	}
		
	
	if((camera_mode == 0) && (tsl1401_White > 40)){//全白にする
		tsl1401_Wide = 127;tsl1401_Center64 = 64;						/* 白一面 */
		
	}else if((tsl1401_White > 3) && ((linestop - linestart) > 4)){//白が少なすぎない && ラインを探す範囲が狭すぎない
	
		tsl1401_Wide = tsl1401_Rsensor - tsl1401_Lsensor;					/* 幅を求める */	
		tsl1401_Center64 = (tsl1401_Lsensor + tsl1401_Rsensor) >> 1;		/* 重心を求める */	
			
			
		//ライン細すぎ || ( 前回、黒又は白一色ではない && ハーフラインなどではない &&  (急にラインが移動した))
		//if((((camera_mode == 1) && (tsl1401_Wide < 3)) || ((camera_mode != 1) && (tsl1401_Wide < 4))) || ((tsl1401_Center_lasttime != 64) && (tsl1401_White < 13) && (((tsl1401_Center64 - tsl1401_Center_lasttime) > 10) || ((tsl1401_Center64 - tsl1401_Center_lasttime) < -10)))){
		//ライン細すぎ 
    if(((camera_mode == 1) && (tsl1401_Wide < 3)) || ((camera_mode != 1) && (tsl1401_Wide < 8))){
					
			if(tsl1401_Center_lasttime < 64){
						
				WhiteLineWide(tsl1401_Rsensor,linestop);//もう一度ラインを探す			
			}else{
					
				WhiteLineWide(linestart,tsl1401_Lsensor);//もう一度ラインを探す
			}
		}	
	}else{
    //全黒にする
		tsl1401_Wide = 0;tsl1401_Center64 = 64;						/* 黒一面 */
	}	

  tsl1401_Center = tsl1401_Center64 -64;	

  if(tsl1401_WB_ave == 0){
      tsl1401_WB_ave = tsl1401_Ave;//全白、前黒の閾値を更新
  }else{
    if( 4 < tsl1401_Wide && tsl1401_Wide < 20){//ラインが見えている場合
      tsl1401_WB_ave = tsl1401_Ave;//全白、前黒の閾値を更新
    }		
  }
}

//**********************************************************************
// end of file
//**********************************************************************

/*
Ver.1.00 2024.07.07 作成
Ver.1.01 2024.08.09 getAnalogSensor関数のデジタルセンサの状態を追加
*/
