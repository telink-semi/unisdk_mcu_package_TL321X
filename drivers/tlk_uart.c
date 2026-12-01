#include "core/include/tlk_uart.h"
#include "common/include/tlk_init.h"
#include "core/include/tlk_clock.h"
#include "core/include/tlk_core.h"
#include "core/include/tlk_gpio.h"
#include "registers/tlk_chip.h"
#include "registers/tlk_uart.h"

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_BLOCKING) || TLK_IS_ENABLED(CONFIG_TLK_UART_RX_BLOCKING) ||  \
    TLK_IS_ENABLED(CONFIG_TLK_UART_TX_PANIC)
#include "api/include/tlk_time.h"
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_IRQ)
#include "core/include/tlk_plic.h"
#include "properties/tlk_plic.h"
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_DMA)
#include "core/include/tlk_dma.h"
#include "properties/tlk_dma.h"
#include "registers/tlk_dma.h"
#endif

/* ==== ENUM HELPERS ==== */
enum tlk_uart_irq
{
    // RX FIFO count reached the trigger level. Cleared by HW when the FIFO is read below it.
    // Writing 1 clears the RX FIFO
    TLK_UART_IRQ_RXFIFO = TLK_BIT(2),

    // TX FIFO count is at or below the trigger level. Cleared by HW when the FIFO is filled
    // above it. Writing 1 clears the TX FIFO
    TLK_UART_IRQ_TXFIFO = TLK_BIT(3),

    // RX line is silent for the RX timeout after the data. Cleared manually
    TLK_UART_IRQ_RXDONE = TLK_BIT(4),

    // TX FIFO got empty and the last byte is sent. Cleared manually
    TLK_UART_IRQ_TXDONE = TLK_BIT(5),

    // Parity, frame or break error. Cleared manually
    TLK_UART_IRQ_RXERR = TLK_BIT(6),
};
/* ==== ENUM HELPERS ==== */

/* ==== DMA CONFIG STRUCTURE HELPERS ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_DMA)
static const struct tlk_dma_config tlk_uart_tx_dma_config = {
    .dst_req_sel    = 0,
    .src_req_sel    = 0,
    .dst_addr_ctrl  = TLK_DMA_ADDR_FIX,
    .src_addr_ctrl  = TLK_DMA_ADDR_INCREMENT,
    .dstmode        = TLK_DMA_HANDSHAKE_MODE,
    .srcmode        = TLK_DMA_NORMAL_MODE,
    .dstwidth       = TLK_DMA_WORD_WIDTH,
    .srcwidth       = TLK_DMA_WORD_WIDTH,
    .src_burst_size = TLK_DMA_BURST_1_TRANSFER,
    .read_num_en    = 0,
    .priority       = 0,
    .write_num_en   = 0,
    .auto_en        = 0,
};
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
static const struct tlk_dma_config tlk_uart_rx_dma_config = {
    .dst_req_sel    = 0,
    .src_req_sel    = 0,
    .dst_addr_ctrl  = TLK_DMA_ADDR_INCREMENT,
    .src_addr_ctrl  = TLK_DMA_ADDR_FIX,
    .dstmode        = TLK_DMA_NORMAL_MODE,
    .srcmode        = TLK_DMA_HANDSHAKE_MODE,
    .dstwidth       = TLK_DMA_WORD_WIDTH,
    .srcwidth       = TLK_DMA_WORD_WIDTH,
    .src_burst_size = TLK_DMA_BURST_1_TRANSFER,
    .read_num_en    = 0,
    .priority       = 0,
    .write_num_en   = 0,
    .auto_en        = 0,
};
#endif
/* ==== DMA CONFIG STRUCTURE HELPERS ==== */

/* ==== UART RETENTION STRUCTURE HELPERS ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
struct tlk_uart_retention
{
    struct tlk_uart_config config;

    // port_pin.pin == TLK_GPIO_PIN_NONE means the line is not started

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_TX)
    struct tlk_gpio_port_pin tx_port_pin;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
    struct tlk_gpio_port_pin rx_port_pin;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_RTS)
    struct tlk_gpio_port_pin  rts_port_pin;
    enum tlk_uart_fc_polarity rts_polarity;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_CTS)
    struct tlk_gpio_port_pin  cts_port_pin;
    enum tlk_uart_fc_polarity cts_polarity;
#endif
};
#endif
/* ==== UART RETENTION STRUCTURE HELPERS ==== */

/* ==== UART DEVICE STRUCTURE HELPERS ==== */
struct tlk_uart_device
{
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    // NULL if PM is disabled for this UART
    struct tlk_uart_retention* retention;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_USE_IRQ)
    volatile tlk_uart_tx_handler_t tx_handler;
    volatile uint32_t              tx_buff_size;
    const uint8_t* volatile tx_buff;
    volatile uint32_t tx_cnt;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_USE_IRQ)
    volatile tlk_uart_rx_handler_t rx_handler;
    volatile uint32_t              rx_buff_size;
    uint8_t* volatile rx_buff;
    volatile uint32_t rx_cnt;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
    volatile tlk_uart_cycle_handler_t rx_cycle_handler;
    const struct tlk_uart_cycle_buffer* volatile rx_cycle_buffs;
    volatile uint32_t rx_cycle_count;
    volatile uint32_t rx_cycle_index;
#endif

    const uint8_t uart_num;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_IRQ)
    const uint8_t irq_num;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_DMA)
    const uint8_t    tx_dma_function : 5;
    volatile uint8_t tx_dma_chn      : 3;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
    const uint8_t    rx_dma_function : 5;
    volatile uint8_t rx_dma_chn      : 3;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_RTS)
    const uint8_t rts_pin_function;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_CTS)
    const uint8_t cts_pin_function;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_TX)
    const uint8_t tx_pin_function;

    uint8_t          tx_async_mode : 2;
    volatile uint8_t tx_byte_index : 2;
    volatile uint8_t tx_busy       : 1;
    volatile uint8_t tx_async_busy : 1;
    volatile uint8_t tx_aborted    : 1;
    uint8_t          reserved0     : 1;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
    const uint8_t rx_pin_function;

    uint8_t          rx_async_mode : 2;
    volatile uint8_t rx_byte_index : 2;
    volatile uint8_t rx_busy       : 1;
    volatile uint8_t rx_async_busy : 1;
    volatile uint8_t rx_cycle      : 1;
    uint8_t          reserved1     : 1;
#endif
};

#define TLK_UART_DEFINE_DEVICE(num)                                                                \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num##_PM_DEVICE,                                               \
                   (struct tlk_uart_retention tlk_uart##num##_retention;))                         \
                                                                                                   \
    struct tlk_uart_device tlk_uart##num = {                                                       \
        .uart_num = num,                                                                           \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_IRQ, (.irq_num = UNISDK_PLIC_IRQ_NUM_UART##num, ))      \
                                                                                                   \
            TLK_IF_ENABLED(CONFIG_TLK_UART_TX_DMA,                                                 \
                           (.tx_dma_function = UNISDK_DMA_FUNC_NUM_UART##num##_TX, ))              \
                TLK_IF_ENABLED(CONFIG_TLK_UART_RX_DMA,                                             \
                               (.rx_dma_function = UNISDK_DMA_FUNC_NUM_UART##num##_RX, ))          \
                                                                                                   \
                    TLK_IF_ENABLED(CONFIG_TLK_UART_FC_RTS,                                         \
                                   (.rts_pin_function = TLK_GPIO_MUX_UART##num##_RTS, ))           \
                        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_CTS,                                     \
                                       (.cts_pin_function = TLK_GPIO_MUX_UART##num##_CTS, ))       \
                                                                                                   \
                            TLK_IF_ENABLED(CONFIG_TLK_UART_USE_TX,                                 \
                                           (.tx_pin_function = TLK_GPIO_MUX_UART##num##_TX, ))     \
                                TLK_IF_ENABLED(CONFIG_TLK_UART_USE_RX,                             \
                                               (.rx_pin_function = TLK_GPIO_MUX_UART##num##_RX, )) \
                                                                                                   \
                                    TLK_IF_ENABLED(CONFIG_TLK_UART##num##_PM_DEVICE,               \
                                                   (.retention = &tlk_uart##num##_retention, ))};

#define TLK_UART_DEFINE_DEVICE_IF_ENABLED(num)                                                     \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num, (TLK_UART_DEFINE_DEVICE(num)))

TLK_FOR_CALL(UNISDK_UART_COUNT, TLK_UART_DEFINE_DEVICE_IF_ENABLED)
/* ==== UART DEVICE STRUCTURE HELPERS ==== */

/* ==== IRQ HELPERS ==== */
static uint32_t tlk_uart_irq_check_status(struct tlk_uart_device* dev, enum tlk_uart_irq status)
{
    return tlk_uart_reg(dev->uart_num).irq_status & status;
}

static void tlk_uart_irq_clr_status(struct tlk_uart_device* dev, enum tlk_uart_irq status)
{
    // Writing 1 to RXFIFO/TXFIFO clears that FIFO, and RXERR/TXDONE clear does it too. The
    // software byte index is reset with the FIFO. RXDONE clear doesn't touch the FIFO
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
    if (status & TLK_UART_IRQ_RXERR)
    {
        tlk_uart_reg(dev->uart_num).irq_status = TLK_UART_IRQ_RXFIFO;
        dev->rx_byte_index                     = 0;
    }
    if (status & TLK_UART_IRQ_RXFIFO)
    {
        dev->rx_byte_index = 0;
    }
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_TX)
    if (status & TLK_UART_IRQ_TXDONE)
    {
        tlk_uart_reg(dev->uart_num).irq_status = TLK_UART_IRQ_TXFIFO;
        dev->tx_byte_index                     = 0;
    }
    if (status & TLK_UART_IRQ_TXFIFO)
    {
        dev->tx_byte_index = 0;
    }
#endif

    tlk_uart_reg(dev->uart_num).irq_status = status;
}

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_IRQ)
static void tlk_uart_irq_enable(struct tlk_uart_device* dev, enum tlk_uart_irq irqs)
{
    // Block interrupts, so an ISR can not change the mask between read and write
    uint32_t r = tlk_core_interrupt_disable();
    tlk_uart_reg(dev->uart_num).rx_timeout1 |= irqs;
    tlk_core_interrupt_restore(r);
}

static void tlk_uart_irq_disable(struct tlk_uart_device* dev, enum tlk_uart_irq irqs)
{
    // Block interrupts, so an ISR can not change the mask between read and write
    uint32_t r = tlk_core_interrupt_disable();
    tlk_uart_reg(dev->uart_num).rx_timeout1 &= ~irqs;
    tlk_core_interrupt_restore(r);
}
#endif
/* ==== IRQ HELPERS ==== */

/* ==== TX ASYNC HELPERS ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_USE_IRQ)
/*
 * Stops sending the rest of the async transfer and marks it aborted, so it ends with
 * TLK_UART_ABORTED. The transfer itself is ended by tlk_uart_tx_async_end.
 */
static _tlk_attribute_ram_code_sec_ void tlk_uart_tx_async_stop(struct tlk_uart_device* dev)
{
    dev->tx_aborted = 1;

    switch (dev->tx_async_mode)
    {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_IRQ)
    case TLK_UART_MODE_IRQ:
        tlk_uart_irq_disable(dev, TLK_UART_IRQ_TXFIFO);
        break;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_DMA)
    case TLK_UART_MODE_DMA:
        tlk_dma_chn_transfer_stop(dev->tx_dma_chn);
        break;
#endif

    default:
        break;
    }
}

/*
 * Ends the async transfer (on TX_DONE in the ISR, or in tlk_uart_tx_async_abort) and returns the
 * result for its handler.
 */
static _tlk_attribute_ram_code_sec_ struct tlk_uart_xfer_status
tlk_uart_tx_async_end(struct tlk_uart_device* dev)
{
    struct tlk_uart_xfer_status result = {.status = TLK_UART_ABORTED, .count = 0};

    switch (dev->tx_async_mode)
    {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_IRQ)
    case TLK_UART_MODE_IRQ:
        tlk_uart_irq_disable(dev, TLK_UART_IRQ_TXDONE | TLK_UART_IRQ_TXFIFO);

        // On abort the bytes still in the FIFO are dropped (cleared below). On TX_DONE it's empty
        result.count = dev->tx_cnt - tlk_uart_reg(dev->uart_num).buf_cnt_bit.tx_buf_cnt;

        if (!dev->tx_aborted)
        {
            // TX_DONE before all bytes were written: the ISR was delayed
            result.status =
                (dev->tx_cnt != dev->tx_buff_size) ? TLK_UART_TX_INCOMPLETE : TLK_UART_OK;
        }
        break;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_DMA)
    case TLK_UART_MODE_DMA:
        tlk_uart_irq_disable(dev, TLK_UART_IRQ_TXDONE);

        // On abort the number of sent bytes is unknown
        if (!dev->tx_aborted)
        {
            result.status = TLK_UART_OK;
            result.count  = dev->tx_buff_size;
        }
        break;
#endif

    default:
        break;
    }

    // Also clears the TX FIFO and resets tx_byte_index
    tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE);

    dev->tx_aborted    = 0;
    dev->tx_async_busy = 0;

    return result;
}
#endif
/* ==== TX ASYNC HELPERS ==== */

/* ==== CONFIG HELPERS ==== */
static void tlk_uart_reset_hw_fsm(struct tlk_uart_device* dev)
{
    if (dev->uart_num == 0)
    { // TLK_UART0
        tlk_reset_reg.reset0_bit.uart0 = 0;
        tlk_reset_reg.reset0_bit.uart0 = 1;
    }
    else if (dev->uart_num == 1)
    { // TLK_UART1
        tlk_reset_reg.reset0_bit.uart1 = 0;
        tlk_reset_reg.reset0_bit.uart1 = 1;
    }
    else
    { // TLK_UART2
        tlk_reset_reg.t_reset5_bit.uart2 = 0;
        tlk_reset_reg.t_reset5_bit.uart2 = 1;
    }

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_TX)
    dev->tx_byte_index = 0;
#endif
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
    dev->rx_byte_index = 0;
#endif
}

static uint8_t tlk_uart_is_prime(uint32_t n)
{
    uint32_t i = 5;
    if (n <= 3)
    {
        return 1; // Treated as prime, so the caller adds 1 (bwpc must be larger than 2)
    }
    else if ((n % 2 == 0) || (n % 3 == 0))
    {
        return 0;
    }
    else
    {
        for (i = 5; i * i < n; i += 6)
        {
            if ((n % i == 0) || (n % (i + 2)) == 0)
            {
                return 0;
            }
        }
        return 1;
    }
}

static void tlk_uart_cal_div_and_bwpc(uint32_t baudrate, uint32_t pclk, uint16_t* div,
                                      uint8_t* bwpc)
{
    uint8_t  i = 0, j = 0;
    uint32_t primeInt = 0;
    uint8_t  primeDec = 0;
    uint32_t D_intdec[13], D_int[13];
    uint8_t  D_dec[13];

    primeInt = pclk / baudrate;
    primeDec = 10 * pclk / baudrate - 10 * primeInt;

    if (tlk_uart_is_prime(primeInt))
    {
        primeInt += 1; // Prime can not be split into div and bwpc
    }
    else
    {
        if (primeDec > 5)
        {
            primeInt += 1;
            if (tlk_uart_is_prime(primeInt))
            {
                primeInt -= 1;
            }
        }
    }

    for (i = 3; i <= 15; i++)
    {
        D_intdec[i - 3] = (10 * primeInt) / (i + 1);                     // value x10
        D_dec[i - 3]    = D_intdec[i - 3] - 10 * (D_intdec[i - 3] / 10); // decimal digit
        D_int[i - 3]    = D_intdec[i - 3] / 10;                          // integer part
    }

    // Find the smallest and the largest decimal digit
    uint8_t  position_min = 0, position_max = 0;
    uint32_t min = 0xffffffff, max = 0x00;
    for (j = 0; j < 13; j++)
    {
        if ((D_dec[j] <= min) && (D_int[j] != 0x01))
        {
            min          = D_dec[j];
            position_min = j;
        }
        if (D_dec[j] >= max)
        {
            max          = D_dec[j];
            position_max = j;
        }
    }

    if ((D_dec[position_min] < 5) && (D_dec[position_max] >= 5))
    {
        if (D_dec[position_min] < (10 - D_dec[position_max]))
        {
            *bwpc = position_min + 3;
            *div  = D_int[position_min] - 1;
        }
        else
        {
            *bwpc = position_max + 3;
            *div  = D_int[position_max];
        }
    }
    else if ((D_dec[position_min] < 5) && (D_dec[position_max] < 5))
    {
        *bwpc = position_min + 3;
        *div  = D_int[position_min] - 1;
    }
    else
    {
        *bwpc = position_max + 3;
        *div  = D_int[position_max];
    }
}

static void tlk_uart_init(struct tlk_uart_device* dev, uint16_t div, uint8_t bwpc,
                          enum tlk_uart_parity parity, enum tlk_uart_stop_bit stop_bit)
{
    tlk_uart_reg(dev->uart_num).control0_bit.bpwc    = bwpc;
    tlk_uart_reg(dev->uart_num).clock_div            = div;
    tlk_uart_reg(dev->uart_num).clock_div_bit.div_en = 1;

    if (parity)
    {
        tlk_uart_reg(dev->uart_num).control1_bit.parity_en = 1;

        if (parity == TLK_UART_PARITY_EVEN)
        {
            tlk_uart_reg(dev->uart_num).control1_bit.parity_polarity = 0;
        }
        else if (parity == TLK_UART_PARITY_ODD)
        {
            tlk_uart_reg(dev->uart_num).control1_bit.parity_polarity = 1;
        }
    }
    else
    {
        tlk_uart_reg(dev->uart_num).control1_bit.parity_en = 0;
    }

    tlk_uart_reg(dev->uart_num).control1_bit.stop_bit = stop_bit;
}

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
static uint8_t tlk_uart_calc_frame_bits(enum tlk_uart_parity   parity,
                                        enum tlk_uart_stop_bit stop_bit)
{
    uint8_t bits = 1 + 8; /* start + data */

    if (parity != TLK_UART_PARITY_NONE)
    {
        bits += 1;
    }

    switch (stop_bit)
    {
    case TLK_UART_STOP_BIT_ONE:
        bits += 1;
        break;
    case TLK_UART_STOP_BIT_ONE_DOT_FIVE:
    case TLK_UART_STOP_BIT_TWO:
        bits += 2;
        break;
    }

    return bits;
}

static void tlk_uart_rx_set_timeout_with_exp(struct tlk_uart_device* dev, uint8_t bwpc,
                                             uint8_t bit_cnt, enum tlk_uart_rx_timeout_mul mul,
                                             uint8_t rxtimeout_exp)
{
    tlk_uart_reg(dev->uart_num).rx_timeout0           = (bwpc + 1) * bit_cnt; // one frame time
    tlk_uart_reg(dev->uart_num).rx_timeout1_bit.scale = mul;
    tlk_uart_reg(dev->uart_num).rxtimeout_o_exp       = rxtimeout_exp;
}
#endif
/* ==== CONFIG HELPERS ==== */

/* ==== SEND HELPERS ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_BLOCKING) || TLK_IS_ENABLED(CONFIG_TLK_UART_TX_IRQ) ||       \
    TLK_IS_ENABLED(CONFIG_TLK_UART_TX_PANIC)
static bool tlk_uart_tx_fifo_is_full(struct tlk_uart_device* dev)
{
    return tlk_uart_reg(dev->uart_num).buf_cnt_bit.tx_buf_cnt == 8;
}

_tlk_attribute_ram_code_sec_ static void tlk_uart_send_byte(struct tlk_uart_device* dev,
                                                            uint8_t                 data)
{
    tlk_uart_reg(dev->uart_num).data_buf[dev->tx_byte_index] = data;
    dev->tx_byte_index++;
    dev->tx_byte_index &= 0x03;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_BLOCKING) || TLK_IS_ENABLED(CONFIG_TLK_UART_TX_PANIC)
// Polled transmission. Fills the TX FIFO until TX_DONE is set or the timeout expires, *count is
// the number of bytes written to the FIFO. TX_DONE means the FIFO got empty: all data is sent, or
// the MCU was delayed (e.g. by IRQ) and the rest must be sent after clearing TX_DONE.
// Returns true on TX_DONE, false on timeout.
static bool tlk_uart_tx_fill(struct tlk_uart_device* dev, const uint8_t* buff, uint32_t buff_size,
                             uint32_t* count, uint32_t start_us, uint32_t timeout_us)
{
    while (tlk_api_time_micros() - start_us < timeout_us)
    {
        while (!tlk_uart_tx_fifo_is_full(dev) &&
               !tlk_uart_irq_check_status(dev, TLK_UART_IRQ_TXDONE) && *count != buff_size)
        {
            tlk_uart_send_byte(dev, buff[(*count)++]);
        }

        if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_TXDONE))
        {
            return true;
        }
    }

    return false;
}
#endif
/* ==== SEND HELPERS ==== */

/* ==== RECEIVE HELPERS ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
static uint8_t tlk_uart_rx_fifo_get_count(struct tlk_uart_device* dev)
{
    return tlk_uart_reg(dev->uart_num).buf_cnt_bit.rx_buf_cnt;
}

_tlk_attribute_ram_code_sec_ static uint8_t tlk_uart_read_byte(struct tlk_uart_device* dev)
{
    uint8_t rx_data = tlk_uart_reg(dev->uart_num).data_buf[dev->rx_byte_index];
    dev->rx_byte_index++;
    dev->rx_byte_index &= 0x03;
    return rx_data;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
_tlk_attribute_ram_code_sec_ static void tlk_uart_rx_dma_calculate_size(struct tlk_uart_device* dev)
{
    /* Words moved by DMA (it reads the RX FIFO by 4 bytes) */
    uint32_t dma_words =
        dev->rx_buff_size / 4 - tlk_dma_reg.chn[dev->rx_dma_chn].size_bit.tran_size;

    /* rcnt[2:0] - number of valid bytes in the last word. We need only [1:0] */
    uint8_t tail = tlk_uart_reg(dev->uart_num).status_bit.rcnt & 0x03;

    dev->rx_cnt = dma_words * 4 - ((4 - tail) & 0x03);
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
_tlk_attribute_ram_code_sec_ static void tlk_uart_rx_cycle_next(struct tlk_uart_device* dev)
{
    if (++dev->rx_cycle_index == dev->rx_cycle_count)
    {
        dev->rx_cycle_index = 0;
    }

    dev->rx_cnt       = 0;
    dev->rx_buff_size = dev->rx_cycle_buffs[dev->rx_cycle_index].size;
    dev->rx_buff      = dev->rx_cycle_buffs[dev->rx_cycle_index].data;
}
#endif
/* ==== RECEIVE HELPERS ==== */

/* ==== DRIVER APIs ==== */

/* === Common APIs === */
enum tlk_uart_status tlk_uart_configure(struct tlk_uart_device*       dev,
                                        const struct tlk_uart_config* config)
{
    if ((dev == NULL) || (config == NULL))
    {
        return TLK_UART_INVALID_ARG;
    }

    // Common configuration
    uint16_t div  = 0;
    uint8_t  bwpc = 0;

    tlk_uart_reset_hw_fsm(dev);
    tlk_uart_cal_div_and_bwpc(config->baudrate, tlk_sys_clk->pclk * 1000 * 1000, &div, &bwpc);
    tlk_uart_init(dev, div, bwpc, config->parity, config->stop_bit);

    // Flow control configuration
    tlk_uart_reg(dev->uart_num).control1_bit.cts_en = 0;
    tlk_uart_reg(dev->uart_num).control2_bit.rts_en = 0;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_RTS)
    tlk_uart_reg(dev->uart_num).control0_bit.rxtimeout_rts_en = 1;
    tlk_uart_reg(dev->uart_num).control2_bit.rts_manual_en    = 0;
    tlk_uart_reg(dev->uart_num).control4_bit.rxdone_rts_en    = 0;
#endif

    // TX configuration
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_TX)
    tlk_uart_reg(dev->uart_num).control3_bit.tx_irq_trig_lvl = 4; // tlk_uart_tx_irq_set_trig_level
#endif

    // RX configuration
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
    uint8_t frame_bits = tlk_uart_calc_frame_bits(config->parity, config->stop_bit);
    tlk_uart_rx_set_timeout_with_exp(dev, bwpc, frame_bits, config->rx_timeout_mul, 0);

    tlk_uart_reg(dev->uart_num).control3_bit.rx_irq_trig_lvl = 4; // tlk_uart_rx_irq_set_trig_level
    tlk_uart_reg(dev->uart_num).control0_bit.auto_rxclr_en = 0; // tlk_uart_rx_fifo_set_auto_clr_ptr
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_IRQ)
    tlk_plic_interrupt_enable(dev->irq_num);
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->config = *config;
    }
#endif

    return TLK_UART_OK;
}
/* === Common APIs === */

/* === TX APIs === */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_TX)
enum tlk_uart_status tlk_uart_tx_configure(struct tlk_uart_device*        dev,
                                           const struct tlk_gpio_port_pin port_pin)
{
    if ((dev == NULL) || (port_pin.pin == TLK_GPIO_PIN_NONE))
    {
        return TLK_UART_INVALID_ARG;
    }

    tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_PULL_UP);
    tlk_gpio_set_mux(port_pin.port, port_pin.pin, dev->tx_pin_function);
    tlk_gpio_disable(port_pin.port, port_pin.pin);

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->tx_port_pin = port_pin;
    }
#endif

    return TLK_UART_OK;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_BLOCKING)
struct tlk_uart_xfer_status tlk_uart_tx(struct tlk_uart_device* dev, const uint8_t* buff,
                                        uint32_t buff_size, uint32_t timeout_us)
{
    struct tlk_uart_xfer_status tx_status = {0};

    // Check input parameters
    if ((dev == NULL) || (buff == NULL) || !buff_size || !timeout_us)
    {
        tx_status.status = TLK_UART_INVALID_ARG;
        return tx_status;
    }

    if (dev->tx_busy || dev->tx_async_busy)
    {
        tx_status.status = TLK_UART_BUSY;
        return tx_status;
    }

    dev->tx_busy = 1;

    // Blocking mode configuration
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_USE_IRQ)
    tlk_uart_irq_disable(dev, TLK_UART_IRQ_TXDONE | TLK_UART_IRQ_TXFIFO);
#endif
    tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE);

    uint32_t start_us = tlk_api_time_micros();

    // Stop on TX_DONE - FIFO got empty, MCU was delayed (e.g. by IRQ or tlk_uart_tx_panic)
    if (tlk_uart_tx_fill(dev, buff, buff_size, &tx_status.count, start_us, timeout_us))
    {
        tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE);
        tx_status.status = (tx_status.count != buff_size) ? TLK_UART_TX_INCOMPLETE : TLK_UART_OK;
    }
    else
    {
        tx_status.status = TLK_UART_TIMEOUT;
    }

    dev->tx_busy = 0;

    return tx_status;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_PANIC)
/*
 * A transfer interrupted by panic (blocking or async) is ended by its owner: panic leaves TX_DONE
 * set, and every TX path ends on TX_DONE. Clearing TX_DONE also clears the TX FIFO and resets
 * tx_byte_index, so they match again even if the owner was interrupted in tlk_uart_send_byte.
 */

struct tlk_uart_xfer_status tlk_uart_tx_panic(struct tlk_uart_device* dev, const uint8_t* buff,
                                              uint32_t buff_size, uint32_t timeout_us)
{
    struct tlk_uart_xfer_status tx_status = {0};

    // Check input parameters
    if ((dev == NULL) || (buff == NULL) || !buff_size || !timeout_us)
    {
        tx_status.status = TLK_UART_INVALID_ARG;
        return tx_status;
    }

    uint32_t irq      = tlk_core_interrupt_disable();
    uint32_t start_us = tlk_api_time_micros();

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_USE_IRQ)
    // Only stopped, not ended: the handler must not run in the panic context. The ISR ends it on
    // TX_DONE (left set below) once interrupts are enabled
    if (dev->tx_async_busy)
    {
        tlk_uart_tx_async_stop(dev);
    }
#endif

    // Let the bytes of the interrupted transfer go out, then clear the TX FIFO
    while (tlk_uart_reg(dev->uart_num).buf_cnt_bit.tx_buf_cnt &&
           (tlk_api_time_micros() - start_us < timeout_us))
    {
    }
    tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE);

    tx_status.status = TLK_UART_TIMEOUT;

    while (tlk_uart_tx_fill(dev, buff, buff_size, &tx_status.count, start_us, timeout_us))
    {
        if (tx_status.count == buff_size)
        {
            // TX_DONE after the last byte: everything is sent
            tx_status.status = TLK_UART_OK;
            break;
        }

        // FIFO got empty in the middle (e.g. a slow memory read): clear TX_DONE and continue
        tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE);
    }

    // The interrupted owner (blocking call or async ISR) needs TX_DONE to finish. Otherwise clear
    // it (on timeout also drops the FIFO), so a new async transfer doesn't see a stale one.
    if (!dev->tx_busy && !dev->tx_async_busy)
    {
        tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE);
    }

    tlk_core_interrupt_restore(irq);
    return tx_status;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_USE_IRQ)
enum tlk_uart_status tlk_uart_tx_async_set_mode(struct tlk_uart_device*  dev,
                                                enum tlk_uart_async_mode mode)
{
    if (dev == NULL)
    {
        return TLK_UART_INVALID_ARG;
    }

    if (dev->tx_busy || dev->tx_async_busy)
    {
        return TLK_UART_BUSY;
    }

    switch (mode)
    {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_IRQ)
    case TLK_UART_MODE_IRQ:
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_DMA)
    case TLK_UART_MODE_DMA:
#endif

        dev->tx_async_mode = mode;
        break;

    default:
        return TLK_UART_INVALID_MODE;
    }

    return TLK_UART_OK;
}

enum tlk_uart_status tlk_uart_tx_async(struct tlk_uart_device* dev, const uint8_t* buff,
                                       uint32_t buff_size, tlk_uart_tx_handler_t tx_handler)
{
    // Check input parameters
    if ((dev == NULL) || (buff == NULL) || !buff_size || (tx_handler == NULL))
    {
        return TLK_UART_INVALID_ARG;
    }

    if (dev->tx_busy || dev->tx_async_busy)
    {
        return TLK_UART_BUSY;
    }

    switch (dev->tx_async_mode)
    {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_IRQ)
    case TLK_UART_MODE_IRQ:
        dev->tx_cnt       = 0;
        dev->tx_handler   = tx_handler;
        dev->tx_buff_size = buff_size;
        dev->tx_buff      = buff;

        // IRQ mode configuration
        tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE); // 1. Clear old IRQs

        dev->tx_async_busy = 1; // 2. Start the async TX
        tlk_uart_irq_enable(dev, TLK_UART_IRQ_TXDONE | TLK_UART_IRQ_TXFIFO); // 3. Enable IRQs

        break;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_DMA)
    case TLK_UART_MODE_DMA:
        // DMA moves words, so the buffer must be 4-byte aligned
        if ((uint32_t) buff % 4)
        {
            return TLK_UART_INVALID_ARG;
        }

        dev->tx_handler   = tx_handler;
        dev->tx_buff_size = buff_size;

        // DMA mode configuration
        tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_TXDONE); // 1. Clear old IRQs

        dev->tx_async_busy = 1;                        // 2. Start the async TX
        tlk_uart_irq_enable(dev, TLK_UART_IRQ_TXDONE); // 3. Enable IRQs
        tlk_dma_chn_transfer_configure(dev->tx_dma_chn,
                                       (uint32_t) (buff),
                                       (uint32_t) tlk_uart_reg(dev->uart_num).data_buf,
                                       buff_size);

        tlk_dma_chn_transfer_start(dev->tx_dma_chn); // 4. Start the DMA transfer

        break;
#endif

    default:
        return TLK_UART_INVALID_MODE;
    }

    return TLK_UART_OK;
}

enum tlk_uart_status tlk_uart_tx_async_abort(struct tlk_uart_device* dev)
{
    if (dev == NULL)
    {
        return TLK_UART_INVALID_ARG;
    }

    if (!dev->tx_async_busy)
    {
        return TLK_UART_OK;
    }

    tlk_uart_tx_handler_t handler = dev->tx_handler;

    // TX_DONE already pending: the transfer has ended, just its interrupt didn't run yet
    if (!tlk_uart_irq_check_status(dev, TLK_UART_IRQ_TXDONE))
    {
        tlk_uart_tx_async_stop(dev);
    }

    struct tlk_uart_xfer_status result = tlk_uart_tx_async_end(dev);

    handler(result);

    return TLK_UART_OK;
}
#endif
/* === TX APIs === */

/* === RX APIs === */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_RX)
enum tlk_uart_status tlk_uart_rx_configure(struct tlk_uart_device*        dev,
                                           const struct tlk_gpio_port_pin port_pin)
{
    if ((dev == NULL) || (port_pin.pin == TLK_GPIO_PIN_NONE))
    {
        return TLK_UART_INVALID_ARG;
    }

    tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_PULL_UP);
    tlk_gpio_set_mux(port_pin.port, port_pin.pin, dev->rx_pin_function);
    tlk_gpio_disable(port_pin.port, port_pin.pin);

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->rx_port_pin = port_pin;
    }
#endif

    return TLK_UART_OK;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_BLOCKING)
struct tlk_uart_xfer_status tlk_uart_rx(struct tlk_uart_device* dev, uint8_t* buff,
                                        uint32_t buff_size, uint32_t timeout_us)
{
    struct tlk_uart_xfer_status rx_status = {0};

    // Check input parameters
    if ((dev == NULL) || (buff == NULL) || !buff_size || !timeout_us)
    {
        rx_status.status = TLK_UART_INVALID_ARG;
        return rx_status;
    }

    if (dev->rx_busy || dev->rx_async_busy)
    {
        rx_status.status = TLK_UART_BUSY;
        return rx_status;
    }

    dev->rx_busy = 1;

    // Blocking mode configuration
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_USE_IRQ)
    tlk_uart_irq_disable(dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
#endif
    tlk_uart_reg(dev->uart_num).control0_bit.ndma_rxdone_en = 1;
    tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);

    uint32_t start_us = tlk_api_time_micros();

    while (tlk_api_time_micros() - start_us < timeout_us)
    {
        // 0. Read RX_DONE before the FIFO. If read after, bytes that came while the MCU was
        // delayed between the two could be missed: RX_DONE would look like it came after them
        bool rx_done = tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXDONE);

        // 1. If RX_ERROR exists - don't read next (new) bytes, because they can be broken
        if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXERR))
        {
            tlk_uart_irq_clr_status(
                dev,
                TLK_UART_IRQ_RXDONE |
                    TLK_UART_IRQ_RXERR); // Clean RX_ERR (also clears RX_FIFO) + RX_DONE
            dev->rx_busy = 0;

            rx_status.status = TLK_UART_ERROR;
            return rx_status;
        }

        // 2. Read the data contained in the FIFO
        while (tlk_uart_rx_fifo_get_count(dev) && (rx_status.count != buff_size))
        {
            buff[rx_status.count++] = tlk_uart_read_byte(dev);
        }

        // 3. If the buffer is full, check whether this is the end of the current receiving session
        // or if more bytes are still arriving.
        while (rx_status.count == buff_size)
        {
            // 3.0. Read RX_DONE before checking the FIFO (see step 0)
            rx_done = tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXDONE);

            // 3.1. If RX_ERROR exists - means that new data is coming in the current receiving
            // session, but it (data) failed with an error
            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXERR))
            {
                tlk_uart_irq_clr_status(
                    dev,
                    TLK_UART_IRQ_RXDONE |
                        TLK_UART_IRQ_RXERR); // Clean RX_ERR (also clears RX_FIFO) + RX_DONE
                dev->rx_busy = 0;

                rx_status.status = TLK_UART_RX_OVERFLOW;
                return rx_status;
            }

            // 3.2. If the new bytes exist in FIFO - user buffer is small to receive all data of the
            // current receiving session
            if (tlk_uart_rx_fifo_get_count(dev))
            {
                dev->rx_busy = 0;

                rx_status.status = TLK_UART_RX_OVERFLOW;
                return rx_status;
            }

            // 3.3. If the RX_DONE irq occurs - means that received data size of the current
            // receiving session is equal to the user buffer size
            if (rx_done)
            {
                tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE);
                dev->rx_busy = 0;

                rx_status.status = TLK_UART_OK;
                return rx_status;
            }

            // 3.4. Timeout
            if (tlk_api_time_micros() - start_us >= timeout_us)
            {
                dev->rx_busy = 0;

                rx_status.status = TLK_UART_TIMEOUT;
                return rx_status;
            }
        }

        // 4. If the buffer is not full, and rx_done irq occurs - means that current receiving
        // session is successfully done
        if (rx_done)
        {
            tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE);
            dev->rx_busy = 0;

            rx_status.status = TLK_UART_OK;
            return rx_status;
        }
    }

    dev->rx_busy = 0;

    rx_status.status = TLK_UART_TIMEOUT;
    return rx_status;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_USE_IRQ)
enum tlk_uart_status tlk_uart_rx_async_set_mode(struct tlk_uart_device*  dev,
                                                enum tlk_uart_async_mode mode)
{
    if (dev == NULL)
    {
        return TLK_UART_INVALID_ARG;
    }

    if (dev->rx_busy || dev->rx_async_busy)
    {
        return TLK_UART_BUSY;
    }

    switch (mode)
    {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ)
    case TLK_UART_MODE_IRQ:
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
    case TLK_UART_MODE_DMA:
    case TLK_UART_MODE_DMA_TAIL:
#endif

        dev->rx_async_mode = mode;
        break;

    default:
        return TLK_UART_INVALID_MODE;
    }

    return TLK_UART_OK;
}

enum tlk_uart_status tlk_uart_rx_async(struct tlk_uart_device* dev, uint8_t* buff,
                                       uint32_t buff_size, tlk_uart_rx_handler_t rx_handler)
{
    // Check input parameters
    if ((dev == NULL) || (buff == NULL) || !buff_size || (rx_handler == NULL))
    {
        return TLK_UART_INVALID_ARG;
    }

    if (dev->rx_busy || dev->rx_async_busy)
    {
        return TLK_UART_BUSY;
    }

    switch (dev->rx_async_mode)
    {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ)
    case TLK_UART_MODE_IRQ:
        dev->rx_cnt       = 0;
        dev->rx_handler   = rx_handler;
        dev->rx_buff_size = buff_size;
        dev->rx_buff      = buff;

        // IRQ mode configuration
        tlk_uart_reg(dev->uart_num).control0_bit.ndma_rxdone_en =
            1; // 1. Set rxdone enable for NDMA mode
        tlk_uart_irq_clr_status(dev,
                                TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO |
                                    TLK_UART_IRQ_RXERR); // 2. Clear old IRQs

        dev->rx_async_busy = 1; // 3. Start the async RX
        tlk_uart_irq_enable(
            dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR); // 4. Enable IRQs

        break;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
    case TLK_UART_MODE_DMA:
        if (buff_size < 4)
        {
            return TLK_UART_INVALID_ARG;
        }

        // Intentional fall-through: DMA mode shares the DMA_TAIL setup below.
        // The only difference is the buff_size >= 4 check above.
        __attribute__((fallthrough));

    case TLK_UART_MODE_DMA_TAIL:
        // DMA moves words, so the buffer must be 4-byte aligned (no DMA if smaller than 4)
        if ((buff_size >= 4) && ((uint32_t) buff % 4))
        {
            return TLK_UART_INVALID_ARG;
        }

        dev->rx_cnt       = 0;
        dev->rx_handler   = rx_handler;
        dev->rx_buff_size = buff_size;
        dev->rx_buff      = buff;

        // DMA mode configuration
        tlk_uart_reg(dev->uart_num).control0_bit.ndma_rxdone_en =
            0; // 1. Set rxdone disable for DMA mode
        tlk_uart_irq_clr_status(dev,
                                TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO |
                                    TLK_UART_IRQ_RXERR); // 2. Clear old IRQs

        dev->rx_async_busy = 1;                                             // 3. Start the async RX
        tlk_uart_irq_enable(dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXERR); // 4. Enable IRQs

        // Subtract 3 so the DMA transfer size is calculated using only complete
        // 4-byte words. Without this, the transfer size is rounded up and the DMA
        // may write past the end of the destination buffer.
        tlk_dma_chn_transfer_configure(dev->rx_dma_chn,
                                       (uint32_t) tlk_uart_reg(dev->uart_num).data_buf,
                                       (uint32_t) (buff),
                                       buff_size - 3);

        if (buff_size < 4)
        {
            tlk_uart_irq_enable(dev, TLK_UART_IRQ_RXFIFO); // 4. Just start RX_FIFO IRQ for len < 4
        }
        else
        {
            tlk_dma_chn_transfer_start(dev->rx_dma_chn); // 4. Start the DMA transfer
        }

        break;
#endif

    default:
        return TLK_UART_INVALID_MODE;
    }

    return TLK_UART_OK;
}

enum tlk_uart_status tlk_uart_rx_async_abort(struct tlk_uart_device* dev)
{
    if (dev == NULL)
    {
        return TLK_UART_INVALID_ARG;
    }

    if (!dev->rx_async_busy)
    {
        return TLK_UART_OK;
    }

    tlk_uart_irq_disable(dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
    if ((dev->rx_async_mode == TLK_UART_MODE_DMA) || (dev->rx_async_mode == TLK_UART_MODE_DMA_TAIL))
    {
        // A DMA_TAIL buffer smaller than 4 bytes has no DMA, it's read by the CPU only
        if (dev->rx_buff_size >= 4)
        {
            tlk_dma_chn_transfer_stop(dev->rx_dma_chn);
            tlk_uart_rx_dma_calculate_size(dev);
        }
    }
#endif

    while (tlk_uart_rx_fifo_get_count(dev) && (dev->rx_cnt != dev->rx_buff_size))
    {
        dev->rx_buff[dev->rx_cnt++] = tlk_uart_read_byte(dev);
    }

    tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);

    struct tlk_uart_xfer_status result = {.status = TLK_UART_ABORTED, .count = dev->rx_cnt};
    dev->rx_async_busy                 = 0;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
    if (dev->rx_cycle)
    {
        tlk_uart_cycle_handler_t cycle_handler = dev->rx_cycle_handler;
        uint32_t                 index         = dev->rx_cycle_index;

        dev->rx_cycle = 0;

        cycle_handler(index, result);
        return TLK_UART_OK;
    }
#endif

    tlk_uart_rx_handler_t handler = dev->rx_handler;

    handler(result);
    return TLK_UART_OK;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
enum tlk_uart_status tlk_uart_rx_cycle(struct tlk_uart_device*             dev,
                                       const struct tlk_uart_cycle_buffer* buffs,
                                       uint32_t buff_count, tlk_uart_cycle_handler_t rx_handler)
{
    // Check input parameters
    if ((dev == NULL) || (buffs == NULL) || !buff_count || (rx_handler == NULL))
    {
        return TLK_UART_INVALID_ARG;
    }

    for (uint32_t i = 0; i < buff_count; i++)
    {
        if ((buffs[i].data == NULL) || !buffs[i].size)
        {
            return TLK_UART_INVALID_ARG;
        }
    }

    if (dev->rx_busy || dev->rx_async_busy)
    {
        return TLK_UART_BUSY;
    }

    tlk_uart_rx_async_set_mode(dev, TLK_UART_MODE_IRQ);

    dev->rx_cycle_handler = rx_handler;
    dev->rx_cycle_buffs   = buffs;
    dev->rx_cycle_count   = buff_count;
    dev->rx_cycle_index   = 0;

    dev->rx_cnt       = 0;
    dev->rx_buff_size = buffs[0].size;
    dev->rx_buff      = buffs[0].data;

    // IRQ mode configuration
    tlk_uart_reg(dev->uart_num).control0_bit.ndma_rxdone_en =
        1; // 1. Set rxdone enable for NDMA mode
    tlk_uart_irq_clr_status(
        dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR); // 2. Clear old IRQs

    dev->rx_cycle      = 1;
    dev->rx_async_busy = 1; // 3. Start the async RX
    tlk_uart_irq_enable(
        dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR); // 4. Enable IRQs

    return TLK_UART_OK;
}

#endif
/* === RX APIs === */

/* === Flow control APIs === */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_RTS)
enum tlk_uart_status tlk_uart_rts_start(struct tlk_uart_device*   dev,
                                        struct tlk_gpio_port_pin  port_pin,
                                        enum tlk_uart_fc_polarity polarity)
{
    if ((dev == NULL) || (port_pin.pin == TLK_GPIO_PIN_NONE))
    {
        return TLK_UART_INVALID_ARG;
    }

    tlk_gpio_set_mux(port_pin.port, port_pin.pin, dev->rts_pin_function);
    tlk_gpio_disable(port_pin.port, port_pin.pin);

    tlk_uart_reg(dev->uart_num).control2_bit.rts_trig_lvl = CONFIG_TLK_UART_FC_RTS_TRIG_LEVEL;
    tlk_uart_reg(dev->uart_num).control2_bit.rts_pol      = polarity;
    tlk_uart_reg(dev->uart_num).control2_bit.rts_en       = 1;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->rts_port_pin = port_pin;
        dev->retention->rts_polarity = polarity;
    }
#endif

    return TLK_UART_OK;
}

enum tlk_uart_status tlk_uart_rts_stop(struct tlk_uart_device* dev)
{
    if (dev == NULL)
    {
        return TLK_UART_INVALID_ARG;
    }

    tlk_uart_reg(dev->uart_num).control2_bit.rts_en = 0;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->rts_port_pin.pin = TLK_GPIO_PIN_NONE;
    }
#endif

    return TLK_UART_OK;
}
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_FC_CTS)
enum tlk_uart_status tlk_uart_cts_start(struct tlk_uart_device*   dev,
                                        struct tlk_gpio_port_pin  port_pin,
                                        enum tlk_uart_fc_polarity polarity)
{
    if ((dev == NULL) || (port_pin.pin == TLK_GPIO_PIN_NONE))
    {
        return TLK_UART_INVALID_ARG;
    }

    tlk_gpio_configure(port_pin.port, port_pin.pin, TLK_GPIO_INPUT_PULL_UP);
    tlk_gpio_set_mux(port_pin.port, port_pin.pin, dev->cts_pin_function);
    tlk_gpio_disable(port_pin.port, port_pin.pin);

    tlk_uart_reg(dev->uart_num).control1_bit.cts_pol = polarity;
    tlk_uart_reg(dev->uart_num).control1_bit.cts_en  = 1;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->cts_port_pin = port_pin;
        dev->retention->cts_polarity = polarity;
    }
#endif

    return TLK_UART_OK;
}

enum tlk_uart_status tlk_uart_cts_stop(struct tlk_uart_device* dev)
{
    if (dev == NULL)
    {
        return TLK_UART_INVALID_ARG;
    }

    tlk_uart_reg(dev->uart_num).control1_bit.cts_en = 0;

#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
    if (dev->retention != NULL)
    {
        dev->retention->cts_port_pin.pin = TLK_GPIO_PIN_NONE;
    }
#endif

    return TLK_UART_OK;
}
#endif
/* === Flow control APIs === */

/* ==== DRIVER APIs ==== */

/* ==== IRQ HANDLER ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_IRQ)

_tlk_attribute_ram_code_sec_ static void tlk_uart_irq_handle(struct tlk_uart_device* dev)
{
    // Each end of a transfer changes the driver state first and calls the handler last, so the
    // handler can start a new transfer or call an abort

    /* TX handling */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_USE_IRQ)
    {
        tlk_uart_tx_handler_t       tx_handler = NULL;
        struct tlk_uart_xfer_status tx_status  = {0};

        if (dev->tx_async_busy)
        {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_TX_IRQ)
            // After tlk_uart_tx_panic (tx_aborted) only TX_DONE is waited for
            if ((dev->tx_async_mode == TLK_UART_MODE_IRQ) && !dev->tx_aborted &&
                tlk_uart_irq_check_status(dev, TLK_UART_IRQ_TXFIFO))
            {
                // Stop on TX_DONE because FIFO got empty (e.g. ISR was delayed)
                while (!tlk_uart_tx_fifo_is_full(dev) &&
                       !tlk_uart_irq_check_status(dev, TLK_UART_IRQ_TXDONE) &&
                       dev->tx_cnt != dev->tx_buff_size)
                {
                    tlk_uart_send_byte(dev, dev->tx_buff[dev->tx_cnt++]);
                }

                if (dev->tx_cnt == dev->tx_buff_size)
                {
                    tlk_uart_irq_disable(dev, TLK_UART_IRQ_TXFIFO);
                }
            }
#endif

            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_TXDONE))
            {
                tx_handler = dev->tx_handler;
                tx_status  = tlk_uart_tx_async_end(dev);
            }
        }

        if (tx_handler != NULL)
        {
            tx_handler(tx_status);
        }
    }
#endif
    /* TX handling */

    /* RX handling */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_USE_IRQ)
    if (dev->rx_async_busy)
    {
        if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXERR))
        {
            tlk_uart_irq_clr_status(
                dev,
                TLK_UART_IRQ_RXDONE |
                    TLK_UART_IRQ_RXERR); // Clean RX_ERR (also clears RX_FIFO) + RX_DONE

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
            if (dev->rx_cycle)
            {
                tlk_uart_cycle_handler_t    handler = dev->rx_cycle_handler;
                uint32_t                    index   = dev->rx_cycle_index;
                struct tlk_uart_xfer_status result  = {
                    .status =
                        (dev->rx_cnt != dev->rx_buff_size) ? TLK_UART_ERROR : TLK_UART_RX_OVERFLOW,
                    .count = dev->rx_cnt,
                };

                if (dev->rx_cnt)
                {
                    tlk_uart_rx_cycle_next(dev);
                }

                handler(index, result);
                return;
            }
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
            if (dev->rx_async_mode == TLK_UART_MODE_DMA ||
                dev->rx_async_mode == TLK_UART_MODE_DMA_TAIL)
            {
                tlk_dma_chn_transfer_stop(dev->rx_dma_chn);
                tlk_uart_rx_dma_calculate_size(dev);
            }
#endif

            tlk_uart_irq_disable(dev,
                                 TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
            dev->rx_async_busy = 0;

            tlk_uart_rx_handler_t       handler = dev->rx_handler;
            struct tlk_uart_xfer_status result  = {
                .status =
                    (dev->rx_cnt != dev->rx_buff_size) ? TLK_UART_ERROR : TLK_UART_RX_OVERFLOW,
                .count = dev->rx_cnt,
            };

            handler(result);
            return;
        }

        switch (dev->rx_async_mode)
        {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ)
        case TLK_UART_MODE_IRQ:
            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXFIFO))
            {
                while (tlk_uart_rx_fifo_get_count(dev) && (dev->rx_cnt != dev->rx_buff_size))
                {
                    dev->rx_buff[dev->rx_cnt++] = tlk_uart_read_byte(dev);
                }

                // If the buffer is full, and new bytes exist in FIFO - user buffer is small
                // to receive all data of the current receiving session
                if ((dev->rx_cnt == dev->rx_buff_size) && tlk_uart_rx_fifo_get_count(dev))
                {
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
                    if (dev->rx_cycle)
                    {
                        tlk_uart_cycle_handler_t    handler = dev->rx_cycle_handler;
                        uint32_t                    index   = dev->rx_cycle_index;
                        struct tlk_uart_xfer_status result  = {
                            .status = TLK_UART_RX_OVERFLOW,
                            .count  = dev->rx_cnt,
                        };

                        // The rest of the FIFO goes to the next buffer in the next IRQ
                        tlk_uart_rx_cycle_next(dev);

                        handler(index, result);
                        return;
                    }
#endif

                    tlk_uart_irq_disable(
                        dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
                    dev->rx_async_busy = 0;

                    tlk_uart_rx_handler_t       handler = dev->rx_handler;
                    struct tlk_uart_xfer_status result  = {
                        .status = TLK_UART_RX_OVERFLOW,
                        .count  = dev->rx_cnt,
                    };

                    handler(result);
                    return;
                }
            }

            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXDONE))
            {
                while (tlk_uart_rx_fifo_get_count(dev) && (dev->rx_cnt != dev->rx_buff_size))
                {
                    dev->rx_buff[dev->rx_cnt++] = tlk_uart_read_byte(dev);
                }

                // If, in RX_DONE, there is still data in the FIFO after reading out the
                // remaining contents, it means that more data arrived than could fit into
                // the user buffer.

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_IRQ_CYCLE)
                if (dev->rx_cycle)
                {
                    // All bytes are read, so the FIFO is empty: clearing it only resets the FIFO
                    // pointer, no data is lost. Without this reset the next RX_DONE does not come.
                    // Other receptions reset it on start, cycle starts only once
                    if (!tlk_uart_rx_fifo_get_count(dev))
                    {
                        tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO);
                    }

                    // RX_DONE can come after RX_ERROR with no new bytes, so skip an empty buffer
                    if (dev->rx_cnt)
                    {
                        tlk_uart_cycle_handler_t    handler = dev->rx_cycle_handler;
                        uint32_t                    index   = dev->rx_cycle_index;
                        struct tlk_uart_xfer_status result  = {
                            .status = tlk_uart_rx_fifo_get_count(dev) ? TLK_UART_RX_OVERFLOW
                                                                      : TLK_UART_OK,
                            .count  = dev->rx_cnt,
                        };

                        // The rest of the FIFO goes to the next buffer in the next IRQ
                        tlk_uart_rx_cycle_next(dev);

                        handler(index, result);
                        return;
                    }

                    break;
                }
#endif

                tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE);
                tlk_uart_irq_disable(
                    dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
                dev->rx_async_busy = 0;

                tlk_uart_rx_handler_t       handler = dev->rx_handler;
                struct tlk_uart_xfer_status result  = {
                    .status = tlk_uart_rx_fifo_get_count(dev) ? TLK_UART_RX_OVERFLOW : TLK_UART_OK,
                    .count  = dev->rx_cnt,
                };

                handler(result);
                return;
            }

            break;
#endif

#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)
        case TLK_UART_MODE_DMA:
            // In this mode, the RX_FIFO occurs only if data reception continues
            // after the DMA has stopped (because the user buffer limit was reached).
            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXFIFO))
            {
                tlk_uart_rx_dma_calculate_size(dev);

                tlk_uart_irq_disable(
                    dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
                dev->rx_async_busy = 0;

                tlk_uart_rx_handler_t       handler = dev->rx_handler;
                struct tlk_uart_xfer_status result  = {
                    .status = TLK_UART_RX_OVERFLOW,
                    .count  = dev->rx_cnt,
                };

                handler(result);
                return;
            }

            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXDONE))
            {
                tlk_dma_chn_transfer_stop(dev->rx_dma_chn);
                tlk_uart_rx_dma_calculate_size(dev);

                // If, in RX_DONE, there is still data in the FIFO after reading out the
                // remaining contents via DMA, it means that more data arrived than could
                // fit into the user buffer.

                tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE);
                tlk_uart_irq_disable(
                    dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
                dev->rx_async_busy = 0;

                tlk_uart_rx_handler_t       handler = dev->rx_handler;
                struct tlk_uart_xfer_status result  = {
                    .status = tlk_uart_rx_fifo_get_count(dev) ? TLK_UART_RX_OVERFLOW : TLK_UART_OK,
                    .count  = dev->rx_cnt,
                };

                handler(result);
                return;
            }

            break;

        case TLK_UART_MODE_DMA_TAIL:
            if (tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXFIFO) ||
                tlk_uart_irq_check_status(dev, TLK_UART_IRQ_RXDONE))
            {
                tlk_dma_chn_transfer_stop(dev->rx_dma_chn);
                tlk_uart_rx_dma_calculate_size(dev);

                while (tlk_uart_rx_fifo_get_count(dev) && (dev->rx_cnt != dev->rx_buff_size))
                {
                    dev->rx_buff[dev->rx_cnt++] = tlk_uart_read_byte(dev);
                }

                // If there is still data in the FIFO after reading out the remaining
                // contents, it means that more data arrived than could fit into the user
                // buffer.

                tlk_uart_irq_clr_status(dev, TLK_UART_IRQ_RXDONE);
                tlk_uart_irq_disable(
                    dev, TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);
                dev->rx_async_busy = 0;

                tlk_uart_rx_handler_t       handler = dev->rx_handler;
                struct tlk_uart_xfer_status result  = {
                    .status = tlk_uart_rx_fifo_get_count(dev) ? TLK_UART_RX_OVERFLOW : TLK_UART_OK,
                    .count  = dev->rx_cnt,
                };

                handler(result);
                return;
            }

            break;
#endif
        }
    }
#endif
    /* RX handling */
}

#define TLK_UART_IRQ_DECLARE_HANDLER(num)                                                          \
    _tlk_attribute_ram_code_sec_ static void tlk_uart##num##_irq_handle(void)                      \
    {                                                                                              \
        tlk_uart_irq_handle(&tlk_uart##num);                                                       \
    }                                                                                              \
    TLK_PLIC_ISR_REGISTER(tlk_uart##num##_irq_handle, UNISDK_PLIC_IRQ_NUM_UART##num)

#define TLK_UART_IRQ_DECLARE_HANDLER_IF_ENABLED(num)                                               \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num, (TLK_UART_IRQ_DECLARE_HANDLER(num)))

TLK_FOR_CALL(UNISDK_UART_COUNT, TLK_UART_IRQ_DECLARE_HANDLER_IF_ENABLED)
#endif
/* ==== IRQ HANDLER ==== */

/* ==== DMA HELPERS ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_DMA)

// DMA IRQ handler for the UARTn RX
#if TLK_IS_ENABLED(CONFIG_TLK_UART_RX_DMA)

#define TLK_UART_RX_DMA_DECLARE_HANDLER(num)                                                       \
    _tlk_attribute_ram_code_sec_ static void tlk_uart##num##_rx_dma_handle(                        \
        enum tlk_dma_irq_type irq_type)                                                            \
    {                                                                                              \
        if (irq_type == TLK_DMA_IRQ_TC)                                                            \
        {                                                                                          \
            /*                                                                                     \
             * rx_async_busy - TC and RX_DONE may be pending at the same time: RX_DONE makes DMA   \
             * read the tail bytes, and if this is the last word of the buffer, DMA raises TC too. \
             * If the UART IRQ is handled first, the reception is already ended (busy is cleared), \
             * so RXFIFO must not be enabled: nobody would read the FIFO, and the IRQ would fire   \
             * endlessly.                                                                          \
             *                                                                                     \
             * tran_size - if the RX handler has already started a new DMA reception, this TC is   \
             * left from the previous one. The new DMA is still running (tran_size is not 0), so   \
             * RXFIFO must not be enabled yet.                                                     \
             */                                                                                    \
            if (tlk_uart##num.rx_async_busy &&                                                     \
                !tlk_dma_reg.chn[tlk_uart##num.rx_dma_chn].size_bit.tran_size)                     \
            {                                                                                      \
                tlk_uart_irq_enable(&tlk_uart##num, TLK_UART_IRQ_RXFIFO);                          \
            }                                                                                      \
        }                                                                                          \
        else                                                                                       \
        {                                                                                          \
            tlk_uart_rx_dma_calculate_size(&tlk_uart##num);                                        \
                                                                                                   \
            tlk_uart_irq_disable(&tlk_uart##num,                                                   \
                                 TLK_UART_IRQ_RXDONE | TLK_UART_IRQ_RXFIFO | TLK_UART_IRQ_RXERR);  \
            tlk_uart##num.rx_async_busy = 0;                                                       \
                                                                                                   \
            tlk_uart##num.rx_handler((struct tlk_uart_xfer_status){                                \
                .status = TLK_UART_ERROR,                                                          \
                .count  = tlk_uart##num.rx_cnt,                                                    \
            });                                                                                    \
        }                                                                                          \
    }

#define TLK_UART_RX_DMA_DECLARE_HANDLER_IF_ENABLED(num)                                            \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num, (TLK_UART_RX_DMA_DECLARE_HANDLER(num)))

TLK_FOR_CALL(UNISDK_UART_COUNT, TLK_UART_RX_DMA_DECLARE_HANDLER_IF_ENABLED)
#endif

// DMA config for the UARTn
// TODO: Add a check if there is no available channel
#define TLK_UART_DMA_DECLARE_CONFIG(num)                                                           \
    __attribute__((used, noinline)) static void tlk_uart##num##_dma_config(void)                   \
    {                                                                                              \
        TLK_IF_ENABLED(CONFIG_TLK_UART_TX_DMA,                                                     \
                       (tlk_uart##num.tx_dma_chn = tlk_dma_chn_request();                          \
                                                                                                   \
                        struct tlk_dma_config tx_dma_config = tlk_uart_tx_dma_config;              \
                        tx_dma_config.dst_req_sel           = tlk_uart##num.tx_dma_function;       \
                        tlk_dma_chn_configure(tlk_uart##num.tx_dma_chn, &tx_dma_config);))         \
                                                                                                   \
        TLK_IF_ENABLED(                                                                            \
            CONFIG_TLK_UART_RX_DMA,                                                                \
            (tlk_uart##num.rx_dma_chn = tlk_dma_chn_request();                                     \
                                                                                                   \
             struct tlk_dma_config rx_dma_config = tlk_uart_rx_dma_config;                         \
             rx_dma_config.src_req_sel           = tlk_uart##num.rx_dma_function;                  \
             tlk_dma_chn_configure(tlk_uart##num.rx_dma_chn, &rx_dma_config);                      \
                                                                                                   \
             tlk_dma_chn_add_callback(tlk_uart##num.rx_dma_chn, tlk_uart##num##_rx_dma_handle);))  \
    }                                                                                              \
    TLK_REGISTER_PRE_INIT(tlk_uart##num##_dma_config, TLK_INIT_LEVEL_DRIVER, TLK_INIT_PRIORITY_LOW)

#define TLK_UART_DMA_DECLARE_CONFIG_IF_ENABLED(num)                                                \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num, (TLK_UART_DMA_DECLARE_CONFIG(num)))

TLK_FOR_CALL(UNISDK_UART_COUNT, TLK_UART_DMA_DECLARE_CONFIG_IF_ENABLED)
#endif
/* ==== DMA HELPERS ==== */

/* ==== PM DEVICE ==== */
#if TLK_IS_ENABLED(CONFIG_TLK_UART_USE_PM_DEVICE)
#define TLK_UART_RETENTION_DECLARE_RESTORE(num)                                                    \
    static void tlk_uart##num##_retention_restore_suspend(void)                                    \
    {                                                                                              \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_TX,                                                     \
                       (if (tlk_uart##num##_retention.tx_port_pin.pin != TLK_GPIO_PIN_NONE) {      \
                           tlk_uart_tx_configure(&tlk_uart##num,                                   \
                                                 tlk_uart##num##_retention.tx_port_pin);           \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_RX,                                                     \
                       (if (tlk_uart##num##_retention.rx_port_pin.pin != TLK_GPIO_PIN_NONE) {      \
                           tlk_uart_rx_configure(&tlk_uart##num,                                   \
                                                 tlk_uart##num##_retention.rx_port_pin);           \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_RTS,                                                     \
                       (if (tlk_uart##num##_retention.rts_port_pin.pin != TLK_GPIO_PIN_NONE) {     \
                           tlk_uart_rts_start(&tlk_uart##num,                                      \
                                              tlk_uart##num##_retention.rts_port_pin,              \
                                              tlk_uart##num##_retention.rts_polarity);             \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_CTS,                                                     \
                       (if (tlk_uart##num##_retention.cts_port_pin.pin != TLK_GPIO_PIN_NONE) {     \
                           tlk_uart_cts_start(&tlk_uart##num,                                      \
                                              tlk_uart##num##_retention.cts_port_pin,              \
                                              tlk_uart##num##_retention.cts_polarity);             \
                       }))                                                                         \
    }                                                                                              \
                                                                                                   \
    static void tlk_uart##num##_retention_restore(void)                                            \
    {                                                                                              \
        tlk_uart_configure(&tlk_uart##num, &tlk_uart##num##_retention.config);                     \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_TX,                                                     \
                       (if (tlk_uart##num##_retention.tx_port_pin.pin != TLK_GPIO_PIN_NONE) {      \
                           tlk_uart_tx_configure(&tlk_uart##num,                                   \
                                                 tlk_uart##num##_retention.tx_port_pin);           \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_RX,                                                     \
                       (if (tlk_uart##num##_retention.rx_port_pin.pin != TLK_GPIO_PIN_NONE) {      \
                           tlk_uart_rx_configure(&tlk_uart##num,                                   \
                                                 tlk_uart##num##_retention.rx_port_pin);           \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_RTS,                                                     \
                       (if (tlk_uart##num##_retention.rts_port_pin.pin != TLK_GPIO_PIN_NONE) {     \
                           tlk_uart_rts_start(&tlk_uart##num,                                      \
                                              tlk_uart##num##_retention.rts_port_pin,              \
                                              tlk_uart##num##_retention.rts_polarity);             \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_CTS,                                                     \
                       (if (tlk_uart##num##_retention.cts_port_pin.pin != TLK_GPIO_PIN_NONE) {     \
                           tlk_uart_cts_start(&tlk_uart##num,                                      \
                                              tlk_uart##num##_retention.cts_port_pin,              \
                                              tlk_uart##num##_retention.cts_polarity);             \
                       }))                                                                         \
    }                                                                                              \
                                                                                                   \
    static void tlk_uart##num##_before_sleep(void)                                                 \
    {                                                                                              \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_TX,                                                     \
                       (if (tlk_uart##num##_retention.tx_port_pin.pin != TLK_GPIO_PIN_NONE) {      \
                           tlk_gpio_configure(tlk_uart##num##_retention.tx_port_pin.port,          \
                                              tlk_uart##num##_retention.tx_port_pin.pin,           \
                                              TLK_GPIO_INPUT_PULL_UP_10K);                         \
                           tlk_gpio_disable(tlk_uart##num##_retention.tx_port_pin.port,            \
                                            tlk_uart##num##_retention.tx_port_pin.pin);            \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_RX,                                                     \
                       (if (tlk_uart##num##_retention.rx_port_pin.pin != TLK_GPIO_PIN_NONE) {      \
                           tlk_gpio_configure(tlk_uart##num##_retention.rx_port_pin.port,          \
                                              tlk_uart##num##_retention.rx_port_pin.pin,           \
                                              TLK_GPIO_INPUT_PULL_UP_10K);                         \
                           tlk_gpio_disable(tlk_uart##num##_retention.rx_port_pin.port,            \
                                            tlk_uart##num##_retention.rx_port_pin.pin);            \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_RTS,                                                     \
                       (if (tlk_uart##num##_retention.rts_port_pin.pin != TLK_GPIO_PIN_NONE) {     \
                           tlk_gpio_configure(tlk_uart##num##_retention.rts_port_pin.port,         \
                                              tlk_uart##num##_retention.rts_port_pin.pin,          \
                                              TLK_GPIO_INPUT_PULL_UP_10K);                         \
                           tlk_gpio_disable(tlk_uart##num##_retention.rts_port_pin.port,           \
                                            tlk_uart##num##_retention.rts_port_pin.pin);           \
                       }))                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_FC_CTS,                                                     \
                       (if (tlk_uart##num##_retention.cts_port_pin.pin != TLK_GPIO_PIN_NONE) {     \
                           tlk_gpio_configure(tlk_uart##num##_retention.cts_port_pin.port,         \
                                              tlk_uart##num##_retention.cts_port_pin.pin,          \
                                              TLK_GPIO_INPUT_PULL_UP_10K);                         \
                           tlk_gpio_disable(tlk_uart##num##_retention.cts_port_pin.port,           \
                                            tlk_uart##num##_retention.cts_port_pin.pin);           \
                       }))                                                                         \
    }                                                                                              \
                                                                                                   \
    TLK_REGISTER_AFTER_SLEEP(                                                                      \
        tlk_uart##num##_retention_restore, TLK_INIT_LEVEL_DRIVER, TLK_INIT_PRIORITY_NORMAL)        \
    TLK_REGISTER_AFTER_SUSPEND(tlk_uart##num##_retention_restore_suspend,                          \
                               TLK_INIT_LEVEL_DRIVER,                                              \
                               TLK_INIT_PRIORITY_NORMAL)                                           \
    TLK_REGISTER_BEFORE_SLEEP(                                                                     \
        tlk_uart##num##_before_sleep, TLK_INIT_LEVEL_DRIVER, TLK_INIT_PRIORITY_NORMAL)             \
    TLK_REGISTER_BEFORE_SUSPEND(                                                                   \
        tlk_uart##num##_before_sleep, TLK_INIT_LEVEL_DRIVER, TLK_INIT_PRIORITY_NORMAL)

#define TLK_UART_RETENTION_DECLARE_RESTORE_IF_ENABLED(num)                                         \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num##_PM_DEVICE, (TLK_UART_RETENTION_DECLARE_RESTORE(num)))

TLK_FOR_CALL(UNISDK_UART_COUNT, TLK_UART_RETENTION_DECLARE_RESTORE_IF_ENABLED)
#endif
/* ==== PM DEVICE ==== */

/* ==== PREVENT SLEEP ==== */
#define TLK_UART_DECLARE_PREVENT_SLEEP(num)                                                        \
    static bool tlk_uart##num##_prevent_sleep(void)                                                \
    {                                                                                              \
        bool busy = false;                                                                         \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_TX,                                                     \
                       (busy |= tlk_uart##num.tx_busy || tlk_uart##num.tx_async_busy;))            \
        TLK_IF_ENABLED(CONFIG_TLK_UART_USE_RX,                                                     \
                       (busy |= tlk_uart##num.rx_busy || tlk_uart##num.rx_async_busy;))            \
        return busy;                                                                               \
    }                                                                                              \
                                                                                                   \
    TLK_REGISTER_PREVENT_SUSPEND(tlk_uart##num##_prevent_sleep)                                    \
    TLK_REGISTER_PREVENT_SLEEP(tlk_uart##num##_prevent_sleep)

#define TLK_UART_DECLARE_PREVENT_SLEEP_IF_ENABLED(num)                                             \
    TLK_IF_ENABLED(CONFIG_TLK_UART##num##_PREVENT_SLEEP, (TLK_UART_DECLARE_PREVENT_SLEEP(num)))

TLK_FOR_CALL(UNISDK_UART_COUNT, TLK_UART_DECLARE_PREVENT_SLEEP_IF_ENABLED)
/* ==== PREVENT SLEEP ==== */
