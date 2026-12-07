#ifndef HAL_H_
#define HAL_H_

#include "ch.h"
#include <stddef.h>

#ifndef TRUE
#define TRUE 1
#endif
#ifndef FALSE
#define FALSE 0
#endif

#define HAL_USE_SPI TRUE
#define SPI_USE_WAIT TRUE
#define SPI_USE_MUTUAL_EXCLUSION TRUE
#define SPI_DRIVER_EXT_FIELDS void* app_arg; void (*err_cb)(SPIDriver *pspi);

/* Clocks matching STM32F405 defaults */
#define STM32_PCLK1 42000000U
#define STM32_PCLK2 84000000U

/* Enable SPI1 and SPI3 for host tests */
#define STM32_SPI_USE_SPI1 TRUE
#define STM32_SPI_USE_SPI2 FALSE
#define STM32_SPI_USE_SPI3 TRUE
#define STM32_SPI_USE_SPI4 FALSE
#define STM32_SPI_USE_SPI5 FALSE
#define STM32_SPI_USE_SPI6 FALSE

#define STM32_HAS_SPI1 TRUE
#define STM32_HAS_SPI2 FALSE
#define STM32_HAS_SPI3 TRUE
#define STM32_HAS_SPI4 FALSE
#define STM32_HAS_SPI5 FALSE
#define STM32_HAS_SPI6 FALSE

#define STM32_SPI_SPI1_IRQ_PRIORITY 10
#define STM32_SPI_SPI3_IRQ_PRIORITY 10
#define STM32_SPI_SPI1_DMA_PRIORITY 2
#define STM32_SPI_SPI3_DMA_PRIORITY 2
#define OSAL_IRQ_IS_VALID_PRIORITY(p) ((p) >= 0)
#define STM32_DMA_IS_VALID_PRIORITY(p) ((p) >= 0)
#define STM32_ADVANCED_DMA 0

#define STM32_SPI_SPI1_RX_DMA_STREAM 0
#define STM32_SPI_SPI1_TX_DMA_STREAM 1
#define STM32_SPI_SPI3_RX_DMA_STREAM 2
#define STM32_SPI_SPI3_TX_DMA_STREAM 3
#define STM32_SPI1_RX_DMA_CHN 0U
#define STM32_SPI1_TX_DMA_CHN 1U
#define STM32_SPI3_RX_DMA_CHN 2U
#define STM32_SPI3_TX_DMA_CHN 3U
#define STM32_DMA_GETCHANNEL(s, c) ((uint32_t)(s) + (uint32_t)(c))
#define STM32_DMA_STREAM(id) (&host_dma_streams[(id)])

/* DMA constants */
#define STM32_DMA_CR_CHSEL(n) (((uint32_t)(n) & 7U) << 25)
#define STM32_DMA_CR_PL(n) (((uint32_t)(n) & 3U) << 16)
#define STM32_DMA_CR_DIR_P2M (0U << 6)
#define STM32_DMA_CR_DIR_M2P (1U << 6)
#define STM32_DMA_CR_TCIE (1U << 4)
#define STM32_DMA_CR_DMEIE (1U << 1)
#define STM32_DMA_CR_TEIE (1U << 2)
#define STM32_DMA_CR_MINC (1U << 10)
#define STM32_DMA_CR_SIZE_MASK (0xFU << 11)
#define STM32_DMA_CR_PSIZE_BYTE (0U << 11)
#define STM32_DMA_CR_MSIZE_BYTE (0U << 13)
#define STM32_DMA_CR_PSIZE_HWORD (1U << 11)
#define STM32_DMA_CR_MSIZE_HWORD (1U << 13)

#define STM32_DMA_ISR_FEIF (1U << 0)
#define STM32_DMA_ISR_DMEIF (1U << 2)
#define STM32_DMA_ISR_TEIF (1U << 3)
#define STM32_DMA_ISR_HTIF (1U << 4)
#define STM32_DMA_ISR_TCIF (1U << 5)

/* SPI register bits */
#define SPI_CR1_CPHA (1U << 0)
#define SPI_CR1_CPOL (1U << 1)
#define SPI_CR1_MSTR (1U << 2)
#define SPI_CR1_SPE  (1U << 6)
#define SPI_CR1_SSI  (1U << 8)
#define SPI_CR1_SSM  (1U << 9)
#define SPI_CR1_DFF  (1U << 11)

#define SPI_CR2_RXDMAEN (1U << 0)
#define SPI_CR2_TXDMAEN (1U << 1)
#define SPI_CR2_SSOE    (1U << 2)

#define SPI_SR_RXNE (1U << 0)
#define SPI_SR_TXE  (1U << 1)
#define SPI_SR_OVR  (1U << 6)
#define SPI_SR_BSY  (1U << 7)

/* Separate SR and DR onto different 4 KiB pages for mprotect read-order testing */
typedef struct {
	volatile uint32_t CR1;
	volatile uint32_t CR2;
	volatile uint32_t SR;
	uint8_t _page_pad[4096];
	volatile uint32_t DR;
} SPI_TypeDef;

extern SPI_TypeDef *host_spi1_regs;
extern SPI_TypeDef *host_spi3_regs;
#define SPI1 host_spi1_regs
#define SPI3 host_spi3_regs

/* GPIO / PAL */
typedef struct {
	const char *name;
	uint32_t odr;
	uint32_t mode[16];
} stm32_gpio_t;

typedef stm32_gpio_t *ioportid_t;

#define PAL_MODE_OUTPUT_PUSHPULL 0x01U
#define PAL_MODE_ALTERNATE(af) (0x100U | ((uint32_t)(af) & 0xFU))
#define PAL_STM32_OSPEED_HIGHEST 0x10U
#define PAL_STM32_PUDR_FLOATING  0x20U

void host_pal_set_pad(ioportid_t port, uint8_t pad);
void host_pal_clear_pad(ioportid_t port, uint8_t pad);
void host_pal_set_pad_mode(ioportid_t port, uint8_t pad, uint32_t mode);

#define palSetPad(port, pad) host_pal_set_pad((port), (pad))
#define palClearPad(port, pad) host_pal_clear_pad((port), (pad))
#define palSetPadMode(port, pad, mode) host_pal_set_pad_mode((port), (pad), (mode))

/* DMA stream shim */
typedef void (*stm32_dmaisr_t)(void *p, uint32_t flags);

typedef struct {
	int id;
	bool allocated;
	bool enabled;
	stm32_dmaisr_t isr;
	void *isr_param;
	volatile void *periph;
	const void *mem0;
	size_t ndtr;
	uint32_t mode;
	uint32_t disable_count;
} stm32_dma_stream_t;

extern stm32_dma_stream_t host_dma_streams[4];

bool host_dma_stream_allocate(const stm32_dma_stream_t *dmastp,
		uint32_t priority, stm32_dmaisr_t func, void *param);
void host_dma_stream_release(const stm32_dma_stream_t *dmastp);
void host_dma_stream_set_peripheral(const stm32_dma_stream_t *dmastp, volatile void *addr);
void host_dma_stream_set_memory0(const stm32_dma_stream_t *dmastp, const void *addr);
void host_dma_stream_set_transaction_size(const stm32_dma_stream_t *dmastp, size_t n);
void host_dma_stream_set_mode(const stm32_dma_stream_t *dmastp, uint32_t mode);
void host_dma_stream_enable(const stm32_dma_stream_t *dmastp);
void host_dma_stream_disable(const stm32_dma_stream_t *dmastp);

#define dmaStreamAllocate(s, p, f, a) host_dma_stream_allocate((s), (p), (f), (a))
#define dmaStreamRelease(s) host_dma_stream_release((s))
#define dmaStreamSetPeripheral(s, a) host_dma_stream_set_peripheral((s), (a))
#define dmaStreamSetMemory0(s, a) host_dma_stream_set_memory0((s), (a))
#define dmaStreamSetTransactionSize(s, n) host_dma_stream_set_transaction_size((s), (n))
#define dmaStreamSetMode(s, m) host_dma_stream_set_mode((s), (m))
#define dmaStreamEnable(s) host_dma_stream_enable((s))
#define dmaStreamDisable(s) host_dma_stream_disable((s))

/* RCC hooks */
void host_rcc_enable_spi(int unit);
void host_rcc_disable_spi(int unit);
#define rccEnableSPI1(lp)  ((void)(lp), host_rcc_enable_spi(1))
#define rccDisableSPI1(lp) ((void)(lp), host_rcc_disable_spi(1))
#define rccEnableSPI3(lp)  ((void)(lp), host_rcc_enable_spi(3))
#define rccDisableSPI3(lp) ((void)(lp), host_rcc_disable_spi(3))

/* OSAL hooks */
void host_osal_dbg_check(bool cond, const char *msg);
void host_osal_dbg_assert(bool cond, const char *msg);
void host_osal_sys_halt(const char *reason);
void host_osal_sys_lock(void);
void host_osal_sys_unlock(void);
void host_osal_sys_lock_from_isr(void);
void host_osal_sys_unlock_from_isr(void);
msg_t host_osal_thread_suspend_s(thread_reference_t *trp);
void host_osal_thread_resume_i(thread_reference_t *trp, msg_t msg);
void host_osal_mutex_init(mutex_t *mp);
void host_osal_mutex_lock(mutex_t *mp);
void host_osal_mutex_unlock(mutex_t *mp);

#define osalDbgCheck(c) host_osal_dbg_check((c), #c)
#define osalDbgAssert(c, m) host_osal_dbg_assert((c), (m))
#define osalSysHalt(r) host_osal_sys_halt((r))
#define osalSysLock() host_osal_sys_lock()
#define osalSysUnlock() host_osal_sys_unlock()
#define osalSysLockFromISR() host_osal_sys_lock_from_isr()
#define osalSysUnlockFromISR() host_osal_sys_unlock_from_isr()
#define osalThreadSuspendS(trp) host_osal_thread_suspend_s((trp))
#define osalThreadResumeI(trp, m) host_osal_thread_resume_i((trp), (m))
#define osalMutexObjectInit(mp) host_osal_mutex_init((mp))
#define osalMutexLock(mp) host_osal_mutex_lock((mp))
#define osalMutexUnlock(mp) host_osal_mutex_unlock((mp))

/* Identical to hwconf/mcuconf.h:329 */
#define STM32_SPI_DMA_ERROR_HOOK(spip) { if(spip->err_cb) { spip->err_cb(spip); } else { osalSysHalt("DMA failure"); } }

#include "spi.h"

#endif /* HAL_H_ */
