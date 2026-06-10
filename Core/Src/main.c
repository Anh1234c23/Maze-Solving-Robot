/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Robot giải mê cung 10x10 dùng thuật toán Flood Fill
  *
  * Mê cung: 3x3m, chia 10x10 ô (mỗi ô 30x30cm)
  * Robot xuất phát từ góc (0,0), đích là (9,9)
  * Thuật toán Flood Fill: lan tràn từ đích ngược về, robot luôn đi về
  * ô có giá trị nhỏ hơn hiện tại.
  *
  * Phần cứng:
  *   - Cảm biến siêu âm HC-SR04 trên PA2 (đo tường phía trước)
  *   - 2 động cơ DC qua TIM3 CH1-CH4
  *   - Nút B1 để bắt đầu thuật toán
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_host.h"
#include <string.h>
#include <stdint.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define US_PORT         GPIOA
#define US_PIN          GPIO_PIN_2

/* Kích thước mê cung */
#define MAZE_SIZE       10

/* Ngưỡng phát hiện tường (cm) - mỗi ô 30cm */
#define WALL_THRESHOLD  20.0f

/* Thời gian di chuyển qua 1 ô (ms) - hiệu chỉnh theo thực tế */
#define CELL_MOVE_MS    800

/* Thời gian quay 90 độ (ms) - hiệu chỉnh theo thực tế */
#define TURN_90_MS      400

/* Giá trị vô cực cho flood fill */
#define FLOOD_INF       255

/* Hướng */
#define DIR_NORTH       0
#define DIR_EAST        1
#define DIR_SOUTH       2
#define DIR_WEST        3

/* USER CODE END PD */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* Cấu trúc tường của 1 ô: bit0=Bắc, bit1=Đông, bit2=Nam, bit3=Tây */
typedef struct {
    uint8_t walls;      /* bit mask tường */
    uint8_t flood;      /* giá trị flood fill */
    uint8_t visited;    /* đã thăm chưa */
} Cell_t;

/* USER CODE END PTD */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2S_HandleTypeDef hi2s3;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
uint8_t start_flag = 0;

/* Bản đồ mê cung */
Cell_t maze[MAZE_SIZE][MAZE_SIZE];

/* Vị trí & hướng hiện tại của robot */
int8_t robot_x = 0;         /* cột, tăng về Đông */
int8_t robot_y = 0;         /* hàng, tăng về Bắc */
uint8_t robot_dir = DIR_NORTH; /* hướng đầu robot */

/* Tọa độ đích */
const int8_t GOAL_X = 9;
const int8_t GOAL_Y = 9;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */
void Motor_Stop(void);
void Motor_Forward(void);
void Motor_TurnRight(void);
void Motor_TurnLeft(void);
void Motor_TurnAround(void);

float Ultrasonic_Read(void);
void  Ultrasonic_Pin_Output(void);
void  Ultrasonic_Pin_Input(void);
void  delay_us(uint32_t us);

/* Flood Fill */
void  Maze_Init(void);
void  Flood_Fill(void);
uint8_t Has_Wall(int8_t x, int8_t y, uint8_t dir);
void  Set_Wall(int8_t x, int8_t y, uint8_t dir);
void  Scan_Walls(void);
uint8_t Best_Direction(void);
void  Move_Forward_One_Cell(void);
void  Turn_To_Direction(uint8_t target_dir);
void  Maze_Solve(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*---------------------------------------------------------------------------*/
/* ITM printf redirect                                                        */
/*---------------------------------------------------------------------------*/
int _write(int file, char *ptr, int len)
{
    for(int i = 0; i < len; i++) ITM_SendChar(*ptr++);
    return len;
}

/*---------------------------------------------------------------------------*/
/* Ultrasonic HC-SR04                                                         */
/*---------------------------------------------------------------------------*/
void Ultrasonic_Pin_Output(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin   = US_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(US_PORT, &g);
}

void Ultrasonic_Pin_Input(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin  = US_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(US_PORT, &g);
}

void delay_us(uint32_t us)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while(__HAL_TIM_GET_COUNTER(&htim2) < us);
}

float Ultrasonic_Read(void)
{
    Ultrasonic_Pin_Output();
    HAL_GPIO_WritePin(US_PORT, US_PIN, GPIO_PIN_RESET); delay_us(2);
    HAL_GPIO_WritePin(US_PORT, US_PIN, GPIO_PIN_SET);   delay_us(10);
    HAL_GPIO_WritePin(US_PORT, US_PIN, GPIO_PIN_RESET);

    Ultrasonic_Pin_Input();

    uint32_t t0 = HAL_GetTick();
    while(HAL_GPIO_ReadPin(US_PORT, US_PIN) == GPIO_PIN_RESET)
        if(HAL_GetTick() - t0 > 50) return -1.0f;

    __HAL_TIM_SET_COUNTER(&htim2, 0);
    while(HAL_GPIO_ReadPin(US_PORT, US_PIN) == GPIO_PIN_SET)
        if(__HAL_TIM_GET_COUNTER(&htim2) > 30000) break;

    return (float)__HAL_TIM_GET_COUNTER(&htim2) / 58.0f;
}

/*---------------------------------------------------------------------------*/
/* Motor control (TIM3 PWM)                                                   */
/*---------------------------------------------------------------------------*/
#define PWM_SPEED 30000

void Motor_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
}

void Motor_Forward(void)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, PWM_SPEED);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, PWM_SPEED);
}

void Motor_TurnRight(void)
{
    /* Bánh trái tiến, bánh phải lùi → quay phải tại chỗ */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, PWM_SPEED);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, PWM_SPEED);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
}

void Motor_TurnLeft(void)
{
    /* Bánh phải tiến, bánh trái lùi → quay trái tại chỗ */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, PWM_SPEED);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, PWM_SPEED);
}

void Motor_TurnAround(void)
{
    /* Quay 180° = 2 lần quay phải 90° */
    Motor_TurnRight();
    HAL_Delay(TURN_90_MS);
    Motor_TurnRight();
    HAL_Delay(TURN_90_MS);
    Motor_Stop();
}

/*===========================================================================*/
/*                       FLOOD FILL MAZE SOLVER                              */
/*===========================================================================*/

/*---------------------------------------------------------------------------*/
/* Kiểm tra biên hợp lệ                                                      */
/*---------------------------------------------------------------------------*/
static inline uint8_t In_Bounds(int8_t x, int8_t y)
{
    return (x >= 0 && x < MAZE_SIZE && y >= 0 && y < MAZE_SIZE);
}

/*---------------------------------------------------------------------------*/
/* Tường: wall_bit[dir] tương ứng với bit trong maze[y][x].walls             */
/* DIR_NORTH=bit0, DIR_EAST=bit1, DIR_SOUTH=bit2, DIR_WEST=bit3              */
/*---------------------------------------------------------------------------*/
static const uint8_t WALL_BIT[4] = {0x01, 0x02, 0x04, 0x08};

/* Hướng ngược lại */
static const uint8_t OPP_DIR[4] = {DIR_SOUTH, DIR_WEST, DIR_NORTH, DIR_EAST};

/* Offset (dx,dy) theo hướng */
static const int8_t DIR_DX[4] = { 0,  1,  0, -1};  /* N E S W */
static const int8_t DIR_DY[4] = { 1,  0, -1,  0};  /* N E S W */

uint8_t Has_Wall(int8_t x, int8_t y, uint8_t dir)
{
    if(!In_Bounds(x, y)) return 1;  /* ngoài biên = có tường */
    return (maze[y][x].walls & WALL_BIT[dir]) ? 1 : 0;
}

void Set_Wall(int8_t x, int8_t y, uint8_t dir)
{
    if(!In_Bounds(x, y)) return;
    maze[y][x].walls |= WALL_BIT[dir];

    /* Đặt tường đối xứng cho ô bên cạnh */
    int8_t nx = x + DIR_DX[dir];
    int8_t ny = y + DIR_DY[dir];
    if(In_Bounds(nx, ny))
        maze[ny][nx].walls |= WALL_BIT[OPP_DIR[dir]];
}

/*---------------------------------------------------------------------------*/
/* Khởi tạo mê cung                                                          */
/* - Tất cả flood = FLOOD_INF                                                 */
/* - Tường biên ngoài đặt trước                                               */
/* - Ô đích flood = 0                                                         */
/*---------------------------------------------------------------------------*/
void Maze_Init(void)
{
    memset(maze, 0, sizeof(maze));

    /* Đặt tường biên ngoài */
    for(int i = 0; i < MAZE_SIZE; i++)
    {
        Set_Wall(i, 0,            DIR_SOUTH);  /* hàng dưới cùng */
        Set_Wall(i, MAZE_SIZE-1,  DIR_NORTH);  /* hàng trên cùng */
        Set_Wall(0, i,            DIR_WEST);   /* cột trái */
        Set_Wall(MAZE_SIZE-1, i,  DIR_EAST);   /* cột phải */
    }

    /* Flood fill ban đầu: tất cả = FLOOD_INF, đích = 0 */
    for(int y = 0; y < MAZE_SIZE; y++)
        for(int x = 0; x < MAZE_SIZE; x++)
            maze[y][x].flood = FLOOD_INF;

    maze[GOAL_Y][GOAL_X].flood = 0;
}

/*---------------------------------------------------------------------------*/
/* Flood Fill (BFS từ đích)                                                   */
/* Lan tràn ngược từ ô đích, gán khoảng cách tối thiểu cho mỗi ô             */
/*---------------------------------------------------------------------------*/
void Flood_Fill(void)
{
    /* Reset flood (giữ nguyên tường) */
    for(int y = 0; y < MAZE_SIZE; y++)
        for(int x = 0; x < MAZE_SIZE; x++)
            maze[y][x].flood = FLOOD_INF;

    maze[GOAL_Y][GOAL_X].flood = 0;

    /* Queue đơn giản dùng mảng tĩnh */
    int16_t queue[MAZE_SIZE * MAZE_SIZE][2];
    uint16_t head = 0, tail = 0;

    queue[tail][0] = GOAL_X;
    queue[tail][1] = GOAL_Y;
    tail++;

    while(head != tail)
    {
        int8_t cx = (int8_t)queue[head][0];
        int8_t cy = (int8_t)queue[head][1];
        head++;

        uint8_t cur_flood = maze[cy][cx].flood;

        for(uint8_t d = 0; d < 4; d++)
        {
            /* Bỏ qua nếu có tường */
            if(Has_Wall(cx, cy, d)) continue;

            int8_t nx = cx + DIR_DX[d];
            int8_t ny = cy + DIR_DY[d];

            if(!In_Bounds(nx, ny)) continue;

            /* Cập nhật nếu chưa thăm hoặc tìm được đường ngắn hơn */
            if(maze[ny][nx].flood > cur_flood + 1)
            {
                maze[ny][nx].flood = cur_flood + 1;
                queue[tail][0] = nx;
                queue[tail][1] = ny;
                tail++;
            }
        }
    }
}

/*---------------------------------------------------------------------------*/
/* Quét tường xung quanh robot (đo siêu âm theo 4 hướng bằng cách xoay)     */
/* Robot xoay quét rồi quay lại hướng ban đầu                                 */
/*---------------------------------------------------------------------------*/
void Scan_Walls(void)
{
    uint8_t start_dir = robot_dir;

    for(uint8_t scan = 0; scan < 4; scan++)
    {
        /* Hướng tuyệt đối đang kiểm tra = hướng hiện tại của robot */
        float dist = Ultrasonic_Read();
        HAL_Delay(30);

        if(dist > 0 && dist < WALL_THRESHOLD)
        {
            /* Có tường ở hướng robot_dir */
            Set_Wall(robot_x, robot_y, robot_dir);
        }

        /* Xoay phải 90° để đo hướng tiếp theo */
        if(scan < 3)
        {
            Motor_TurnRight();
            HAL_Delay(TURN_90_MS);
            Motor_Stop();
            robot_dir = (robot_dir + 1) % 4;
        }
    }

    /* Quay lại hướng ban đầu */
    Turn_To_Direction(start_dir);
}

/*---------------------------------------------------------------------------*/
/* Tìm hướng tốt nhất (flood nhỏ nhất, không có tường)                        */
/*---------------------------------------------------------------------------*/
uint8_t Best_Direction(void)
{
    uint8_t best_dir   = robot_dir;  /* mặc định giữ nguyên */
    uint8_t best_flood = FLOOD_INF;

    for(uint8_t d = 0; d < 4; d++)
    {
        if(Has_Wall(robot_x, robot_y, d)) continue;

        int8_t nx = robot_x + DIR_DX[d];
        int8_t ny = robot_y + DIR_DY[d];

        if(!In_Bounds(nx, ny)) continue;

        if(maze[ny][nx].flood < best_flood)
        {
            best_flood = maze[ny][nx].flood;
            best_dir   = d;
        }
    }

    return best_dir;
}

/*---------------------------------------------------------------------------*/
/* Xoay robot đến hướng tuyệt đối target_dir                                  */
/*---------------------------------------------------------------------------*/
void Turn_To_Direction(uint8_t target_dir)
{
    if(robot_dir == target_dir) return;

    /* Tính số bước quay phải (0..3) */
    uint8_t steps = (target_dir - robot_dir + 4) % 4;

    for(uint8_t i = 0; i < steps; i++)
    {
        Motor_TurnRight();
        HAL_Delay(TURN_90_MS);
        Motor_Stop();
        HAL_Delay(50);
        robot_dir = (robot_dir + 1) % 4;
    }
}

/*---------------------------------------------------------------------------*/
/* Di chuyển tiến 1 ô                                                         */
/*---------------------------------------------------------------------------*/
void Move_Forward_One_Cell(void)
{
    Motor_Forward();
    HAL_Delay(CELL_MOVE_MS);
    Motor_Stop();
    HAL_Delay(100);

    /* Cập nhật vị trí */
    robot_x += DIR_DX[robot_dir];
    robot_y += DIR_DY[robot_dir];
    maze[robot_y][robot_x].visited = 1;
}

/*---------------------------------------------------------------------------*/
/* THUẬT TOÁN FLOOD FILL GIẢI MÊ CUNG - Hàm chính                            */
/*                                                                            */
/* Thuật toán (Modified Flood Fill - online):                                 */
/* 1. Khởi tạo flood từ đích                                                  */
/* 2. Tại mỗi ô: quét tường → cập nhật flood → đi về hướng flood nhỏ nhất   */
/* 3. Nếu ô hiện tại có flood >= ô best → re-flood (mê cung phức tạp hơn)    */
/* 4. Lặp cho đến khi đến đích                                                */
/*---------------------------------------------------------------------------*/
void Maze_Solve(void)
{
    Maze_Init();
    Flood_Fill();

    robot_x   = 0;
    robot_y   = 0;
    robot_dir = DIR_NORTH;
    maze[0][0].visited = 1;

    while(!(robot_x == GOAL_X && robot_y == GOAL_Y))
    {
        /* Bước 1: Quét tường xung quanh ô hiện tại */
        Scan_Walls();

        /* Bước 2: Re-flood vì tường vừa cập nhật */
        Flood_Fill();

        /* Bước 3: Kiểm tra tắc - không có lối đi (flood == INF) */
        if(maze[robot_y][robot_x].flood == FLOOD_INF)
        {
            /* Mê cung không thể giải - dừng */
            Motor_Stop();
            break;
        }

        /* Bước 4: Chọn hướng tốt nhất */
        uint8_t next_dir = Best_Direction();

        /* Bước 5: Xoay + tiến */
        Turn_To_Direction(next_dir);
        Move_Forward_One_Cell();
    }

    /* Đến đích */
    Motor_Stop();
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* MCU Configuration */
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_HOST_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  /* USER CODE BEGIN 2 */
  HAL_TIM_Base_Start(&htim2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  Motor_Stop();
  /* USER CODE END 2 */

  /* Infinite loop */
  while(1)
  {
    MX_USB_HOST_Process();

    /* -------------------------------------------------------
     * Chờ nhấn nút B1 để bắt đầu thuật toán Flood Fill
     * ------------------------------------------------------- */
    if(start_flag == 0)
    {
        if(HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET)
        {
            HAL_Delay(50);  /* debounce */
            if(HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_SET)
            {
                start_flag = 1;

                /* Chạy thuật toán Flood Fill giải mê cung */
                Maze_Solve();

                /* Sau khi giải xong, reset để có thể chạy lại */
                start_flag = 0;
            }
        }
        continue;
    }
  }
}

/**
  * @brief System Clock Configuration
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if(HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                   | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
  if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

/* ============================================================
   Peripheral Init (giữ nguyên từ code gốc)
   ============================================================ */

static void MX_I2C1_Init(void)
{
  hi2c1.Instance             = I2C1;
  hi2c1.Init.ClockSpeed      = 100000;
  hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1     = 0;
  hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2     = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
  if(HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler();
}

static void MX_I2S3_Init(void)
{
  hi2s3.Instance          = SPI3;
  hi2s3.Init.Mode         = I2S_MODE_MASTER_TX;
  hi2s3.Init.Standard     = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat   = I2S_DATAFORMAT_16B;
  hi2s3.Init.MCLKOutput   = I2S_MCLKOUTPUT_ENABLE;
  hi2s3.Init.AudioFreq    = I2S_AUDIOFREQ_96K;
  hi2s3.Init.CPOL         = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource  = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if(HAL_I2S_Init(&hi2s3) != HAL_OK) Error_Handler();
}

static void MX_SPI1_Init(void)
{
  hspi1.Instance               = SPI1;
  hspi1.Init.Mode              = SPI_MODE_MASTER;
  hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
  hspi1.Init.NSS               = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial     = 10;
  if(HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void MX_TIM2_Init(void)
{
  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig     = {0};
  TIM_IC_InitTypeDef sConfigIC              = {0};

  htim2.Instance               = TIM2;
  htim2.Init.Prescaler         = 167;
  htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim2.Init.Period            = 4294967295;
  htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if(HAL_TIM_Base_Init(&htim2) != HAL_OK) Error_Handler();

  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if(HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) Error_Handler();
  if(HAL_TIM_IC_Init(&htim2) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if(HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigIC.ICPolarity  = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter    = 0;
  if(HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
}

static void MX_TIM3_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC          = {0};

  htim3.Instance               = TIM3;
  htim3.Init.Prescaler         = 83;
  htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim3.Init.Period            = 65535;
  htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if(HAL_TIM_PWM_Init(&htim3) != HAL_OK) Error_Handler();

  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  if(HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK) Error_Handler();

  sConfigOC.OCMode     = TIM_OCMODE_PWM1;
  sConfigOC.Pulse      = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;

  if(HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
  if(HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) Error_Handler();
  if(HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) Error_Handler();
  if(HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK) Error_Handler();

  HAL_TIM_MspPostInit(&htim3);
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOD, LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin|Audio_RST_Pin, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_I2C_SPI_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = PDM_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = CLK_IN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(CLK_IN_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin|Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while(1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) {}
#endif
