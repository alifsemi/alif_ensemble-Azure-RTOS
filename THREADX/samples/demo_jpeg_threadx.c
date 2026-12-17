/* Copyright (C) 2026 Alif Semiconductor - All Rights Reserved.
 * Use, distribution and modification of this code is permitted under the
 * terms stated in the Alif Semiconductor Software License Agreement
 *
 * You should have received a copy of the Alif Semiconductor Software
 * License Agreement with this file. If not, please write to:
 * contact@alifsemi.com, or visit: https://alifsemi.com/license
 *
 */

/**************************************************************************//**
 * @file     demo_jpeg_threadx.c
 * @author   Chandra Bhushan Singh
 * @email    chandrabhushan.singh@alifsemi.com
 * @version  V1.0.0
 * @date     14-April-2026
 * @brief    TestApp to verify JPEG with Azure RTOS
 *           ThreadX as an Operating System.
 * @bug      None.
 * @Note     None.
 ******************************************************************************/

//* System Includes */
#include <stdio.h>
#include <inttypes.h>
#include <jpeg_hantro_vc9000e.h>
#include "tx_api.h"
#include "Driver_CPI.h"

#include "Driver_JPEG.h"

#include "RTE_Device.h"
#include "RTE_Components.h"
#if defined(RTE_Compiler_IO_STDOUT)
#include "retarget_stdout.h"
#endif  /* RTE_Compiler_IO_STDOUT */

#include "board_config.h"
/* PINMUX Driver */
#include "pinconf.h"

#include "Driver_IO.h"

/* SE Services */
#include "se_services_port.h"

#if RTE_ISP
#include "Driver_ISP.h"
#include "vsi_comm_video.h"
#endif

// Set to 0: Use application-defined arx3A0 pin configuration.
// Set to 1: Use Conductor-generated pin configuration (from pins.h).
#define USE_CONDUCTOR_TOOL_PINS_CONFIG 0

/* Camera  Driver instance 0 */
extern ARM_DRIVER_CPI Driver_CPI;
static ARM_DRIVER_CPI *CAMERAdrv = &Driver_CPI;

/* JPEG  Driver instance 0 */
extern ARM_DRIVER_JPEG Driver_JPEG;
static ARM_DRIVER_JPEG *JPEGdrv = &Driver_JPEG;

void jpeg_demo_thread_entry(ULONG thread_input);

/* Define the ThreadX object control blocks...  */
#define DEMO_STACK_SIZE                            8 * 1024
#define DEMO_BYTE_POOL_SIZE                        9120

TX_THREAD                                          jpeg_thread;
TX_BYTE_POOL                                       byte_pool_0;
UCHAR                                              memory_area[DEMO_BYTE_POOL_SIZE];
TX_EVENT_FLAGS_GROUP                               camera_event_flags;

/* @Note: ARX3A0 Camera Sensor configurations
 *        are directly borrowed from ARX3A0 Camera Sensor drivers,
 *        for detail refer ARX3A0 driver.
 *
 * Selected ARX3A0 Camera Sensor configurations:
 *   - Interface     : MIPI CSI2
 *   - Resolution    : 560X560
 *   - Output Format : RAW Bayer10
 */

/* ARX3A0 Camera Sensor Resolution. */
#define ARX3A0_CAMERA_RESOLUTION_560x560           0
#define ARX3A0_CAMERA_RESOLUTION                   ARX3A0_CAMERA_RESOLUTION_560x560

#if (ARX3A0_CAMERA_RESOLUTION == ARX3A0_CAMERA_RESOLUTION_560x560)
#define FRAME_WIDTH                               (560)
#define FRAME_HEIGHT                              (560)
#endif

/* Allocate Camera frame buffer memory using memory pool section in
 *  Linker script (sct scatter) file.
 */

/* pool size for Camera frame buffer:
 *  which will be frame width x frame height
 */
#define FRAMEBUFFER_POOL_SIZE                     ((FRAME_WIDTH) * (FRAME_HEIGHT))

/* pool area for Camera frame buffer.
 *  Allocated in the "camera_frame_buf" section.
 */
uint8_t framebuffer_pool[FRAMEBUFFER_POOL_SIZE] \
        __attribute__((section(".bss.camera_frame_buf")));

enum {
    ISP_PLANAR = 1,
    ISP_SEMIPLANAR,
    ISP_INTERLEAVED,
    ISP_NONE,
};

/* ISP Output image width */
#define ISP_OUTPUT_X    RTE_ISP_OUTPUT_WIDTH

/* ISP output image height */
#define ISP_OUTPUT_Y    RTE_ISP_OUTPUT_HEIGHT

#define ISP_OUTPUT_SIZE_Y  (ISP_OUTPUT_X * ISP_OUTPUT_Y)
#define ISP_AUX_BUFFER_TYPE  ISP_SEMIPLANAR
#define ISP_OUTPUT_SIZE_CBCR  ((ISP_OUTPUT_X * ISP_OUTPUT_Y) >>1 )
#define ISP_OUTPUT_TOTAL_SIZE  (ISP_OUTPUT_SIZE_Y + ISP_OUTPUT_SIZE_CBCR)

#if (ISP_OUTPUT_SIZE_Y)
uint8_t y_buffer[RTE_ISP_BUFFER_COUNT][ISP_OUTPUT_SIZE_Y] \
    __attribute__((section(".bss.lcd_frame_buf"), aligned(32)));
#endif

#if (ISP_OUTPUT_SIZE_CB)
uint8_t cb_buffer[RTE_ISP_BUFFER_COUNT][ISP_OUTPUT_SIZE_CB] \
    __attribute__((section(".bss.lcd_frame_buf"), aligned(32)));
#endif

#if (ISP_OUTPUT_SIZE_CR)
uint8_t cr_buffer[RTE_ISP_BUFFER_COUNT][ISP_OUTPUT_SIZE_CR] \
    __attribute__((section(".bss.lcd_frame_buf"), aligned(32)));
#endif

#if (ISP_OUTPUT_SIZE_CBCR)
uint8_t cbcr_buffer[RTE_ISP_BUFFER_COUNT][ISP_OUTPUT_SIZE_CBCR] \
    __attribute__((section(".bss.lcd_frame_buf"), aligned(32)));
#endif

uint8_t out_buffer[ISP_OUTPUT_SIZE_Y] \
    __attribute__((section(".bss.lcd_frame_buf"), aligned(32)));

VIDEO_BUF_S buffer_array[RTE_ISP_BUFFER_COUNT];

uint32_t size;

/* Camera callback events */
typedef enum {
    CAM_CB_EVENT_CAPTURE_STOPPED      = (1 << 0),
    CAM_CB_EVENT_ERROR                = (1 << 1),
    ISP_VSYNC_CB_EVENT                = (1 << 2),
    ISP_MI_FRAME_DUMP_EVENT           = (1 << 3),
    ISP_CB_EVENT_ERROR                = (1 << 4),
    JPEG_FRAME_READY_CB_EVENT         = (1 << 5),
    JPEG_BUF_FULL_ERR_CB_EVENT        = (1 << 6),
}CAMERA_CB_EVENTS;

/**
 * \fn          void ARM_JPEG_Event_Callback(uint32_t event)
 * \brief       JPEG isr callback
 * \param[in]   event: JPEG Event
 * \return      none
 */
void ARM_JPEG_Event_Callback(uint32_t event)
{
    if (event & ARM_JPEG_EVENT_FRAME_READY) {
        /* Transfer Success: Encoding completed. */
        tx_event_flags_set(&camera_event_flags, JPEG_FRAME_READY_CB_EVENT, TX_OR);
    }

    if (event & ARM_JPEG_EVENT_BUFFER_FULL) {
        /* Transfer Error: Received Buffer Overflow error, Wake-up Thread. */
        tx_event_flags_set(&camera_event_flags, JPEG_BUF_FULL_ERR_CB_EVENT, TX_OR);
    }
}

/**
 * \fn          void camera_callback(uint32_t event)
 * \brief       Camera isr callback
 * \param[in]   event: Camera Event
 * \return      none
 */
void camera_callback(uint32_t event)
{
    if (event & ARM_CPI_EVENT_CAMERA_CAPTURE_STOPPED) {
        /* Transfer Success: Capture Stop detected, Wake-up Thread. */
        tx_event_flags_set(&camera_event_flags, CAM_CB_EVENT_CAPTURE_STOPPED, TX_OR);
    }

#if (!RTE_ISP)
    if (event & ARM_CPI_EVENT_ERR_CAMERA_INPUT_FIFO_OVERRUN) {
        /* Transfer Error: Received input FIFO over-run, Wake-up Thread. */
        tx_event_flags_set(&event_flags, CAM_CB_EVENT_ERROR, TX_OR);
    }

    if (event & ARM_CPI_EVENT_ERR_CAMERA_OUTPUT_FIFO_OVERRUN) {
        /* Transfer Error: Received output FIFO over-run, Wake-up Thread. */
        tx_event_flags_set(&event_flags, CAM_CB_EVENT_ERROR, TX_OR);
    }
#endif

    if (event & ARM_CPI_EVENT_ERR_HARDWARE) {
        /* Transfer Error: Received Hardware error, Wake-up Thread. */
        tx_event_flags_set(&camera_event_flags, CAM_CB_EVENT_ERROR, TX_OR);
    }

    if (event & ARM_ISP_EVENT_FRAME_VSYNC_DETECTED) {
        /* Transfer Success: Received MIPI CSI2 error, Wake-up Thread. */
        tx_event_flags_set(&camera_event_flags, ISP_VSYNC_CB_EVENT, TX_OR);
    }

    if (event & ARM_ISP_EVENT_DATALOSS_DETECTED) {
        /* Transfer Error: Received ISP error, Wake-up Thread. */
        tx_event_flags_set(&camera_event_flags, ISP_CB_EVENT_ERROR, TX_OR);
    }

    if (event & ARM_ISP_MI_EVENT_MP_FRAME_END_DETECTED) {
        /* Transfer Success: ISP dumped buffer to memory, Wake-up Thread. */
        tx_event_flags_set(&camera_event_flags, ISP_MI_FRAME_DUMP_EVENT, TX_OR);
    }
}

#if (!USE_CONDUCTOR_TOOL_PINS_CONFIG)
/**
 * \fn          int32_t i2c_pinmux(void)
 * \brief       i2c hardware pin initialization:
 *                 - PIN-MUX configuration
 *                 - PIN-PAD configuration
 * \param[in]   none
 * \return      0:success; -1:failure
 */
int32_t i2c_pinmux(void)
{
    int32_t ret;

    /* Configure GPIO Pin : P7_2 as I2C1_SDA_C
     * Pad function: PADCTRL_READ_ENABLE |
     *               PADCTRL_DRIVER_DISABLED_PULL_UP
     */
    ret = pinconf_set(PORT_(BOARD_CAMERA_I2C_SDA_GPIO_PORT),
                      BOARD_CAMERA_I2C_SDA_GPIO_PIN,
                      BOARD_CAMERA_I2C_SDA_ALTERNATE_FUNCTION,
                      PADCTRL_READ_ENABLE | PADCTRL_DRIVER_DISABLED_PULL_UP);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: i3c PINMUX and PINPAD failed.\r\n");
        return ret;
    }

    /* Configure GPIO Pin : P7_3 as I2C1_SCL_C
     * Pad function: PADCTRL_READ_ENABLE
     *               PADCTRL_DRIVER_DISABLED_PULL_UP
     */
    ret = pinconf_set(PORT_(BOARD_CAMERA_I2C_SCL_GPIO_PORT),
                      BOARD_CAMERA_I2C_SCL_GPIO_PIN,
                      BOARD_CAMERA_I2C_SCL_ALTERNATE_FUNCTION,
                      PADCTRL_READ_ENABLE | PADCTRL_DRIVER_DISABLED_PULL_UP);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: i3c PINMUX and PINPAD failed.\r\n");
        return ret;
    }

    return 0;
}
#endif

#if (!USE_CONDUCTOR_TOOL_PINS_CONFIG)
/**
 * \fn          int32_t camera_pinmux(void)
 * \brief       Camera hardware pin initialization:
 *                  - PIN-MUX configuration
 * \param[in]   none
 * \return      0:success; -1:failure
 */
int32_t camera_pinmux(void)
{
    int32_t ret;

    ret = pinconf_set(PORT_(BOARD_CAM_XVCLK_A_GPIO_PORT),
                      BOARD_CAM_XVCLK_A_GPIO_PIN,
                      PINMUX_ALTERNATE_FUNCTION_6,
                      0);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: Camera Pin-Mux failed.\r\n");
        return ret;
    }

    return 0;
}
#endif

#if (!USE_CONDUCTOR_TOOL_PINS_CONFIG)
/**
 * \fn          int32_t hardware_init(void)
 * \brief       - i2c hardware pin initialization:
 *                  - PIN-MUX configuration
 *                  - PIN-PAD configuration
 *              - Camera hardware pin initialization:
 *                  - PIN-MUX configuration
 * \param[in]   none
 * \return      0:success; -1:failure
 */
int32_t hardware_init(void)
{
    int32_t ret;

    /* i2c pinmux. */
    ret = i2c_pinmux();
    if (ret != 0) {
        printf("\r\n Error in i3c pinmux.\r\n");
        return ret;
    }

    /* Camera pinmux. */
    ret = camera_pinmux();
    if (ret != 0) {
        printf("\r\n Error in Camera pinmux.\r\n");
        return ret;
    }

    return 0;
}
#endif

/**
 * \fn          void jpeg_demo_thread_entry(ULONG thread_input)
 * \brief       TestApp to verify JPEG Encoder with
 * Azure RTOS ThreadX as an Operating System.
 *
 * This demo thread does:
 * - initialize i2c and Camera hardware pins
 * using PinMux Driver;
 * - initialize DPHY Tx.
 * - initialize Camera driver with Camera Resolution
 * - initialize JPEG driver with required configuration
 * - capture one frame
 * - captured data will be given to ISP to convert raw data
 * to YUV420 Semi-Planar format.
 * - This YUV420 SP frame is given to JPEG encoder for encoding
 * - stop Camera capture
 * - (optional)
 * - dump encoded image data from memory address
 * using any debugger
 * \param[in]   thread_input : thread input
 * \return      none
 */
void jpeg_demo_thread_entry(ULONG thread_input)
{
    INT   ret = 0;
    ULONG actual_events = 0;
    ULONG wait_timer_ticks = 0;
    UINT  service_error_code;
    UINT  error_code;
    run_profile_t runp = {0};
    INT quality;

    ARM_DRIVER_VERSION version;

    ARM_JPEG_INPUT_BUFFER input_buf;
    ARM_JPEG_BUFFER       output_buf;
    ARM_JPEG_FORMAT       jpeg_fmt;

    printf("\r\n \t\t >>> JPEG demo with Azure RTOS ThreadX is starting up!!! <<< \r\n");

    memset(&input_buf, 0, sizeof(input_buf));

    input_buf.plane[0] = y_buffer[0];
    input_buf.plane[1] = cbcr_buffer[0];

    input_buf.plane_pitch[0] = ISP_OUTPUT_X;
    input_buf.plane_pitch[1] = ISP_OUTPUT_X;

    input_buf.num_planes = 3;

    memset(&output_buf, 0, sizeof(output_buf));

    output_buf.buf  = out_buffer;
    output_buf.size = ISP_OUTPUT_SIZE_Y;

    for (int i = 0; i < RTE_ISP_BUFFER_COUNT; i++) {
        buffer_array[i].index = i;
        switch (ISP_AUX_BUFFER_TYPE) {
        case ISP_PLANAR:
            buffer_array[i].numPlanes = 3;
            break;
        case ISP_SEMIPLANAR:
            buffer_array[i].numPlanes = 2;
            break;
        case ISP_NONE:
        case ISP_INTERLEAVED:
        default:
            buffer_array[i].numPlanes = 1;
            break;
        }
        buffer_array[i].imageSize = ISP_OUTPUT_TOTAL_SIZE;
        buffer_array[i].planes[0].dmaPhyAddr = (vsi_dma_t)y_buffer[i];
#if ISP_OUTPUT_SIZE_CB
        buffer_array[i].planes[1].dmaPhyAddr = (vsi_dma_t)cb_buffer[i];
#endif
#if ISP_OUTPUT_SIZE_CR
        buffer_array[i].planes[2].dmaPhyAddr = (vsi_dma_t)cr_buffer[i];
#endif
#if ISP_OUTPUT_SIZE_CBCR
        buffer_array[i].planes[1].dmaPhyAddr = (vsi_dma_t)cbcr_buffer[i];
#endif
    }

    /* Allocated memory address for
     *   - Camera frame buffer
     */
    printf("\n \t frame buffer        pool size: 0x%0X  pool addr: 0x%08" PRIx32 " \r\n ",
            FRAMEBUFFER_POOL_SIZE,
            (uint32_t) framebuffer_pool);

#if USE_CONDUCTOR_TOOL_PINS_CONFIG
    /* pin mux and configuration for all device IOs requested from pins.h */
    ret = board_pins_config();
    if (ret != 0) {
        printf("Error in pin-mux configuration: %" PRId32 "\n", ret);
        return;
    }
#else
    /*
     * NOTE: The I2C and  Camera pins used in this test application are not configured
     * in the board support library.Therefore, it is being configured manually here.
     */
    ret = hardware_init();
    if (ret != 0) {
        printf("Error: CAMERA Hardware Initialize failed: %" PRId32 "\n", ret);
        return;
    }
#endif

    /* Initialize the SE services */
    se_services_port_init();

    /* Enable MIPI Clocks */
    error_code = SERVICES_clocks_enable_clock(se_services_s_handle,
                                              CLKEN_CLK_100M, true,
                                              &service_error_code);
    if (error_code != SERVICES_REQ_SUCCESS) {
        printf("SE: MIPI 100MHz clock enable = %" PRId32 "\n", error_code);
        return;
    }

    error_code = SERVICES_clocks_enable_clock(se_services_s_handle,
                                              CLKEN_HFOSC, true,
                                              &service_error_code);
    if (error_code != SERVICES_REQ_SUCCESS) {
        printf("SE: MIPI 38.4Mhz(HFOSC) clock enable = %" PRId32 "\n", error_code);
        goto error_disable_100mhz_clk;
    }

    /* Get the current run configuration from SE */
    error_code = SERVICES_get_run_cfg(se_services_s_handle,
                                      &runp,
                                      &service_error_code);
    if (error_code) {
        printf("\r\nSE: get_run_cfg error = %d\n", error_code);
        goto error_disable_hfosc_clk;
    }

    /*
     * Note:
     * This demo uses a specific profile setting that only enables the
     * items it needs. For example, it only requests the RAM regions and
     * peripheral power that are relevant for this demo. If you want to adapt
     * this example for your own use case, you should adjust the profile setting
     * accordingly. You can either add any additional items that you need, or
     * remove the request altogether to use the default setting that turns on
     * almost everything.
     */

    runp.memory_blocks = MRAM_MASK | SRAM0_MASK;

    runp.phy_pwr_gating = MIPI_PLL_DPHY_MASK |
                          MIPI_TX_DPHY_MASK |
                          MIPI_RX_DPHY_MASK |
                          LDO_PHY_MASK;

    /* Set the new run configuration */
    error_code = SERVICES_set_run_cfg(se_services_s_handle,
                                      &runp,
                                      &service_error_code);
    if (error_code) {
        printf("\r\nSE: set_run_cfg error = %" PRId32 "\n", error_code);
        goto error_disable_hfosc_clk;
    }

    version = CAMERAdrv->GetVersion();
    printf("\r\n Camera driver version api:0x%" PRIx16 " driver:0x%" PRIx16 " \r\n", version.api,
        version.drv);

    ret = CAMERAdrv->Initialize(camera_callback);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA Initialize failed.\r\n");
        goto error_disable_hfosc_clk;
    }

    ret = JPEGdrv->Initialize(ARM_JPEG_Event_Callback);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: JPEG Initialize failed.\r\n");
        goto error_disable_hfosc_clk;
    }

    /* Power up Camera peripheral */
    ret = CAMERAdrv->PowerControl(ARM_POWER_FULL);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA Power Up failed.\r\n");
        goto error_uninitialize_camera;
    }

    /* Power up Camera peripheral */
    ret = JPEGdrv->PowerControl(ARM_POWER_FULL);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: JPEG Power Up failed.\r\n");
        goto error_poweroff_camera;
    }

    /* Control configuration for camera controller */
    ret = CAMERAdrv->Control(CPI_CONFIGURE, 0);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CPI Configuration failed.\r\n");
        goto error_poweroff_camera;
    }

    /* Control configuration for camera sensor */
    ret = CAMERAdrv->Control(CPI_CAMERA_SENSOR_CONFIGURE, 0);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA SENSOR Configuration failed.\r\n");
        goto error_poweroff_camera;
    }

    /*Control configuration for camera events */
    ret = CAMERAdrv->Control(CPI_EVENTS_CONFIGURE, \
            ARM_CPI_EVENT_CAMERA_CAPTURE_STOPPED | \
            ARM_CPI_EVENT_ERR_CAMERA_INPUT_FIFO_OVERRUN | \
            ARM_CPI_EVENT_ERR_CAMERA_OUTPUT_FIFO_OVERRUN | \
            ARM_CPI_EVENT_ERR_HARDWARE);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA SENSOR Event Configuration failed.\r\n");
        goto error_poweroff_camera;
    }

    jpeg_fmt.width        = ISP_OUTPUT_X;
    jpeg_fmt.height       = ISP_OUTPUT_Y;
    jpeg_fmt.pixel_format = ARM_JPEG_FORMAT_NV12;

    ret = JPEGdrv->Control(ARM_JPEG_CTRL_SET_FORMAT, (uint32_t)&jpeg_fmt);
    if (ret != ARM_DRIVER_OK) {
        printf("JPEG format configuration failed\r\n");
        goto error_poweroff_camera;
    }

    quality = 70;

    /* Control configuration for JPEG encoder */
    ret = JPEGdrv->Control(ARM_JPEG_CTRL_SET_QUALITY, quality);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: JPEG Configuration failed.\r\n");
        goto error_poweroff_camera;
    }

    for (int i = 0; i < RTE_ISP_BUFFER_COUNT; i++) {
        /* Control configuration for camera events */
        ret = CAMERAdrv->Control(ISP_CONTROL_QBUF, (uint32_t) &buffer_array[i]);
        if (ret != ARM_DRIVER_OK) {
            printf("\r\n Error: CAMERA SENSOR Event Configuration failed.\r\n");
            goto error_poweroff_camera;
        }
    }

    printf("\r\n Let's Start encoding Camera Frame...\r\n");
    ret = CAMERAdrv->CaptureFrame(framebuffer_pool);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA Capture Frame failed.\r\n");
        goto error_poweroff_camera;
    }

    /* wait till any event success/error comes in isr callback,
     *  and if event is set then clear that event.
     * if the event flags are not set,
     *  this service suspends for a maximum of 'n' timer-ticks.
     */
    wait_timer_ticks = TX_TIMER_TICKS_PER_SECOND * 5;
    ret = tx_event_flags_get(&camera_event_flags, \
            CAM_CB_EVENT_CAPTURE_STOPPED      |   \
            CAM_CB_EVENT_ERROR                |   \
            ISP_VSYNC_CB_EVENT                |   \
            ISP_MI_FRAME_DUMP_EVENT           |   \
            ISP_CB_EVENT_ERROR,                   \
            TX_OR_CLEAR,                          \
            &actual_events,                       \
            wait_timer_ticks);
    if (ret != TX_SUCCESS) {
        printf("Error: CAMERA tx_event_flags_get failed.\n");
        goto error_poweroff_camera;
    }

    if (!(actual_events & CAM_CB_EVENT_CAPTURE_STOPPED) &&
        (actual_events & CAM_CB_EVENT_ERROR)) {
        /* Error: Camera Capture Frame failed. */
        printf("\r\n \t\t >> Error: CAMERA Capture Frame failed. \r\n");
        goto error_poweroff_camera;
    }

    if (actual_events & ISP_MI_FRAME_DUMP_EVENT) {
        ret = CAMERAdrv->Control(ISP_PROCESS_FRAME_END, 0);
    }

    /* wait for ISP to complete processing */
    tx_thread_sleep((TX_TIMER_TICKS_PER_SECOND * 30) / 1000);

    ret = JPEGdrv->Start(&input_buf, &output_buf);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: JPEG encode Frame failed.\r\n");
        goto error_poweroff_camera;
    }

    wait_timer_ticks = TX_TIMER_TICKS_PER_SECOND * 5;
    ret = tx_event_flags_get(&camera_event_flags, \
			JPEG_FRAME_READY_CB_EVENT          |  \
			JPEG_BUF_FULL_ERR_CB_EVENT,           \
            TX_OR_CLEAR,                          \
            &actual_events,                       \
            wait_timer_ticks);
    if (ret != TX_SUCCESS) {
        printf("Error: JPEG tx_event_flags_get failed.\n");
        goto error_poweroff_camera;
    }

    if (actual_events & JPEG_BUF_FULL_ERR_CB_EVENT) {
        /* Error: JPEG encoding failed. */
        printf("\r\n \t\t >> Error: JPEG encoding failed. \r\n");
        goto error_poweroff_camera;
    }

    if (actual_events & JPEG_FRAME_READY_CB_EVENT) {
        /* JPEG encoding Successful. */
        size = output_buf.size;

        printf("\r\nJPEG encoding successful.");
        printf(" Encoded size = %lu bytes\r\n",
               (unsigned long)size);
    }

    ret = CAMERAdrv->Stop();
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA stop Capture failed.\r\n");
        goto error_poweroff_camera;
    }

    /* How to dump encoded image data from memory address?
     *  1)To dump memory using ARM DS(Development Studio) and Ulink Pro Debugger
     *
     *  Use below command in "Commands" tab:
     *   dump binary memory path_with_filename.fileformat starting_address ending_address
     *
     * example:(update user directory name)
     * dump binary memory /home/user/camera_dump/encoded_image.jpeg 0x020bf680 0x020bf680+0x21f8
     * Buffer size to dump includes = 623 bytes header + compressed image size
     *                                      + 2 byte EOI header.
     */
    printf("\n To dump memory using ARM DS with Ulink Pro Debugger :");
    printf("\n  Use below commands in Commands tab: update user directory name \r\n");

    printf("Ulink:\n   dump binary memory /home/user/camera_dump/encoded_image.jpeg");
    printf(" 0x%" PRIX32 " 0x%" PRIX32 " \r\n", (unsigned int)out_buffer,
           (unsigned int)out_buffer + size + 2);

    printf("\n  This command will dump memory from staring address to ending address \r");
    printf("\n  and store it in to given path with filename.\r\n\r\n");

    printf("\r\n\r\n XXX JPEG Encoder demo thread is halting here! XXX...\r\n");
    printf("\r\n Now User can dump compressed image data from memory address using any debugger!!!\r\n");

    /* wait forever */
    while(1);

error_poweroff_camera:
    /* Power off CAMERA peripheral */
    ret = CAMERAdrv->PowerControl(ARM_POWER_OFF);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA Power OFF failed.\r\n");
    }

error_poweroff_jpeg:
    /* Power off JPEG peripheral */
    ret = JPEGdrv->PowerControl(ARM_POWER_OFF);
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: JPEG Power OFF failed.\r\n");
    }

error_uninitialize_camera:
    /* Un-initialize CAMERA driver */
    ret = CAMERAdrv->Uninitialize();
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: CAMERA Uninitialize failed.\r\n");
    }

error_uninitialize_jpeg:
    /* Un-initialize JPEG driver */
    ret = JPEGdrv->Uninitialize();
    if (ret != ARM_DRIVER_OK) {
        printf("\r\n Error: JPEG Uninitialize failed.\r\n");
    }

error_disable_hfosc_clk:
    error_code = SERVICES_clocks_enable_clock(se_services_s_handle,
                                              CLKEN_HFOSC, false,
                                              &service_error_code);
    if (error_code != SERVICES_REQ_SUCCESS) {
        printf("SE: MIPI 38.4Mhz(HFOSC)  clock disable = %" PRId32 "\n", error_code);
    }

error_disable_100mhz_clk:
    error_code = SERVICES_clocks_enable_clock(se_services_s_handle,
                                              CLKEN_CLK_100M, false,
                                              &service_error_code);
    if (error_code != SERVICES_REQ_SUCCESS) {
        printf("SE: MIPI 100MHz clock disable = %" PRId32 "\n", error_code);
    }

    printf("\r\n XXX JPEG demo thread is exiting XXX...\r\n");
}

/* Define main entry point.  */
int main()
{
    #if defined(RTE_Compiler_IO_STDOUT_User)
    int32_t ret;

    ret = stdout_init();
    if (ret != ARM_DRIVER_OK) {
        while(1) {
        }
    }
    #endif

    /* Enter the ThreadX kernel.  */
    tx_kernel_enter();
}

/* Define what the initial system looks like.  */
void tx_application_define(void *first_unused_memory)
{
    CHAR *pointer  = TX_NULL;
    UINT status    = 0;

    /* Create a byte memory pool from which to allocate the thread stacks.  */
    status = tx_byte_pool_create(&byte_pool_0, "byte pool 0", memory_area, DEMO_BYTE_POOL_SIZE);
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not create byte pool\n");
        return;
    }

    /* Create the event flags group used by jpeg thread */
    status = tx_event_flags_create(&camera_event_flags, "event flags JPEG");
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not create event flags\n");
        goto error_delete_byte_pool;
    }

    /* Allocate the stack for thread.  */
    status = tx_byte_allocate(&byte_pool_0, (VOID **) &pointer, DEMO_STACK_SIZE, TX_NO_WAIT);
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not create byte allocate\n");
        goto error_delete_event_flag;
    }

    /* Create the main thread.  */
    status = tx_thread_create(&jpeg_thread, "JPEG_thread", jpeg_demo_thread_entry, 0,
            pointer, DEMO_STACK_SIZE,
            1, 1, TX_NO_TIME_SLICE, TX_AUTO_START);
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not create thread \n");
        goto error_release_allocated_byte;
    }

    return; //SUCCESS

error_release_allocated_byte:
    status = tx_byte_release((VOID *) pointer);
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not release byte allocate\n");
    }

error_delete_event_flag:
    status = tx_event_flags_delete(&camera_event_flags);
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not delete event flags\n");
    }

error_delete_byte_pool:
    status = tx_byte_pool_delete(&byte_pool_0);
    if (status != TX_SUCCESS) {
        printf("ERROR: Could not delete byte pool\n");
    }

    while(1);
}

///************************ (C) COPYRIGHT ALIF SEMICONDUCTOR *****END OF FILE****/
