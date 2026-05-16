

#include "app_uart.h"

#include "hal_data.h"      // cho R_BSP_SoftwareDelay, thanh ghi PFS, MSTP
#include <stddef.h>
static bool last_packet_was_acked = false;

/* =========================================================
 * PHẦN 1: KHỞI TẠO
 * ========================================================= */

void uart3_init(void) {
    /* Cancel module stop for SCI3 */
    R_MSTP->MSTPCRB_b.MSTPB28 = 0;

    /* Disable TE, RE, etc. */
    R_SCI3->SCR = 0x00;

    /* Non-FIFO mode */
    R_SCI3->FCR_b.FM = 0;

    /* Internal clock, no SCK output */
    R_SCI3->SCR_b.CKE = 0;

    /* Not IIC/SPI mode */
    R_SCI3->SIMR1_b.IICM = 0;
    R_SCI3->SPMR_b.CKPH   = 0;
    R_SCI3->SPMR_b.CKPOL  = 0;

    /* Set format: 8N1, async, CKS=1 (PCLK/4) */
    R_SCI3->SMR   = 0x01;
    R_SCI3->SCMR_b.SMIF  = 0;
    R_SCI3->SCMR_b.SINV  = 0;
    R_SCI3->SCMR_b.SDIR  = 0;
    R_SCI3->SEMR = 0x00;

    /* Set BRR for 9600 baud (assuming PCLK = 100 MHz) */
    R_SCI3->BRR = 80;

    /* Configure pins: P707 = TXD3, P706 = RXD3 */
    R_PMISC->PWPR_b.B0WI  = 0;
    R_PMISC->PWPR_b.PFSWE = 1;

    /* TXD3 on P707 */
    R_PFS->PORT[7].PIN[7].PmnPFS_b.PMR  = 0;
    R_PFS->PORT[7].PIN[7].PmnPFS_b.PSEL = 5;
    R_PFS->PORT[7].PIN[7].PmnPFS_b.PMR  = 1;

    /* RXD3 on P706 */
    R_PFS->PORT[7].PIN[6].PmnPFS_b.PMR  = 0;
    R_PFS->PORT[7].PIN[6].PmnPFS_b.PSEL = 5;
    R_PFS->PORT[7].PIN[6].PmnPFS_b.PMR  = 1;

    R_PMISC->PWPR_b.PFSWE = 0;
    R_PMISC->PWPR_b.B0WI  = 1;

    /* Enable transmitter and receiver */
    R_SCI3->SCR_b.TE = 1;
    R_SCI3->SCR_b.RE = 1;

    /* Flush any garbage */
    volatile uint8_t dummy = R_SCI3->RDR;
    (void)dummy;
}

/* =========================================================
 * PHẦN 2: GỬI GÓI TIN
 * ========================================================= */

static void uart3_send_byte(uint8_t data) {
    while (R_SCI3->SSR_b.TDRE == 0);
    R_SCI3->TDR = data;
}

void uart3_send_packet(SystemData_t *pkt) {
    const uint8_t *raw_bytes = (const uint8_t *)pkt;
    const size_t   len       = sizeof(SystemData_t);

    /* Không cần critical section vì không dùng ngắt UART */
    uart3_send_byte(0xAA);
    for (size_t i = 0; i < len; i++) {
        uart3_send_byte(raw_bytes[i]);
    }
    uart3_send_byte(0x55);
    while (R_SCI3->SSR_b.TEND == 0);
}

/* =========================================================
 * PHẦN 3: CHỜ ACK
 * ========================================================= */

static void uart3_clear_errors(void) {
    volatile uint8_t dummy = R_SCI3->RDR;
    (void)dummy;
    R_SCI3->SSR_b.ORER = 0;
    R_SCI3->SSR_b.FER  = 0;
    R_SCI3->SSR_b.PER  = 0;
    volatile uint8_t ssr_check = R_SCI3->SSR;
    (void)ssr_check;
}

bool uart3_wait_ack(uint32_t timeout_ms) {
    for (uint32_t i = 0; i < timeout_ms; i++) {
        if (R_SCI3->SSR_b.ORER || R_SCI3->SSR_b.FER || R_SCI3->SSR_b.PER) {
            uart3_clear_errors();
        }
        if (R_SCI3->SSR_b.RDRF) {
            uint8_t val = R_SCI3->RDR;
            if (val == 'A') {
                last_packet_was_acked = true;
                return true;
            }
        }
        R_BSP_SoftwareDelay(1, BSP_DELAY_UNITS_MILLISECONDS);
    }
    last_packet_was_acked = false;
    return false;
}

/* =========================================================
 * PHẦN 4: KIỂM TRA KẾT NỐI
 * ========================================================= */

bool uart3_check_connection(void) {
    return last_packet_was_acked;
}
