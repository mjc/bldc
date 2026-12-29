/**
 ******************************************************************************
 * @file    EEPROM_Emulation/src/eeprom.c
 * @author  MCD Application Team
 * @version V1.0.0
 * @date    10-October-2011
 * @brief   This file provides all the EEPROM emulation firmware functions.
 ******************************************************************************
 * @attention
 *
 * THE PRESENT FIRMWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
 * WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE
 * TIME. AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY
 * DIRECT, INDIRECT OR CONSEQUENTIAL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING
 * FROM THE CONTENT OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE
 * CODING INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
 *
 * <h2><center>&copy; COPYRIGHT 2011 STMicroelectronics</center></h2>
 ******************************************************************************
 */

/** @addtogroup EEPROM_Emulation
 * @{
 */

/* Includes ------------------------------------------------------------------*/
#include "eeprom.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
#define EE_TOTAL_SLOTS          ((uint32_t)((PAGE_SIZE - 4U) / 4U))

/* Private macro -------------------------------------------------------------*/
static inline uint32_t ee_read32(uint32_t addr)
{
	return *(__IO uint32_t *)(uintptr_t)addr;
}
/* Private variables ---------------------------------------------------------*/

/* Virtual address defined by the user: 0x0000 and 0xFFFF are reserved. */
extern uint16_t VirtAddVar(uint16_t ind);

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os")
#endif

/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
static uint16_t EE_FindPage(bool reject_pending);
static uint32_t EE_PageBaseAddress(uint16_t Page);
static uint32_t EE_ScanPageFreeSlots(uint16_t Page, uint32_t *first_free);
static uint16_t EE_ReadVariableFromPage(uint16_t Page, uint16_t VirtAddress, uint16_t *Data);
static uint16_t EE_VerifyPageFullWriteVariable(uint16_t Page, uint16_t VirtAddress, uint16_t Data);
static uint16_t EE_StartPageTransfer(uint16_t *new_page_out);
static uint16_t EE_ErasePageIfNotEmpty(uint16_t Page);

static __attribute__((noinline)) uint32_t eeprom_dcache_set(uint32_t enable_mask)
{
	uint32_t acr = FLASH->ACR;
	uint32_t base = acr & ~(FLASH_ACR_DCEN | FLASH_ACR_DCRST);
	FLASH->ACR = base;
	__DSB(); __ISB();
	FLASH_DataCacheReset();
	FLASH->ACR = base;
	__DSB(); __ISB();
	if (enable_mask & FLASH_ACR_DCEN)
	{
		FLASH->ACR = base | FLASH_ACR_DCEN;
		__DSB(); __ISB();
	}
	return acr;
}

uint32_t eeprom_dcache_suspend(void)
{
	return eeprom_dcache_set(0U);
}

void eeprom_dcache_resume(uint32_t acr)
{
	eeprom_dcache_set(acr);
}

static uint16_t EE_FinalizeReceivePageTransfer(uint16_t ReceivePage)
{
	uint16_t Status = FLASH_ProgramHalfWord(EE_PageBaseAddress(ReceivePage), VALID_PAGE);
	if (Status != FLASH_COMPLETE)
	{
		return Status;
	}
	return EE_ErasePageIfNotEmpty((uint16_t)(ReceivePage ^ 1U));
}

#if defined(__GNUC__) && !defined(__clang__)
__attribute__((noinline, noipa))
#endif
static uint32_t EE_PageBaseAddress(uint16_t Page)
{
	return PAGE0_BASE_ADDRESS + ((uint32_t)Page * PAGE_SIZE);
}

static __attribute__((noinline)) uint32_t EE_ScanPageFreeSlots(uint16_t Page, uint32_t *first_free)
{
	uint32_t addr = EE_PageBaseAddress(Page) + 4U;
	uint32_t FreeSlots = 0U;

	for (uint32_t rem = EE_TOTAL_SLOTS; rem > 0U; rem--, addr += 4U)
	{
		if (ee_read32(addr) == 0xFFFFFFFFU)
		{
			if (first_free != NULL)
			{
				*first_free = addr;
				return 1U;
			}
			FreeSlots++;
		}
	}

	return FreeSlots;
}

static __attribute__((noinline)) uint16_t EE_ReadVariableFromPage(uint16_t Page, uint16_t VirtAddress, uint16_t *Data)
{
	uint32_t addr = EE_PageBaseAddress(Page) + PAGE_SIZE - 4U;

	for (uint32_t rem = EE_TOTAL_SLOTS; rem > 0U; rem--, addr -= 4U)
	{
		uint32_t entry = ee_read32(addr);
		if ((entry >> 16) == VirtAddress)
		{
			*Data = (uint16_t)entry;
			return 0;
		}
	}

	return 1;
}

static uint16_t EE_RecoverPageTransfer(uint16_t ReceivePage)
{
	uint16_t ValidPage = (uint16_t)(ReceivePage ^ 1U);
	uint16_t Existing;
	uint16_t DataVar;

	/* Copy any live variables from ValidPage not already present in ReceivePage.
	 * Checking ReceivePage first makes recovery idempotent across repeated power
	 * losses during either EE_PageTransfer() or EE_Compact() and preserves any
	 * triggering new variable already written at ReceivePage + 4. */
	for (uint16_t VarIdx = 0; VarIdx < NB_OF_VAR; VarIdx++)
	{
		uint16_t VirtAddr = VirtAddVar(VarIdx);
		if ((uint16_t)(VirtAddr + 1U) <= 1U)
		{
			continue;
		}
		if (EE_ReadVariableFromPage(ReceivePage, VirtAddr, &Existing) == 0U)
		{
			continue;
		}
		if (EE_ReadVariableFromPage(ValidPage, VirtAddr, &DataVar) == 0U)
		{
			uint16_t EepromStatus = EE_VerifyPageFullWriteVariable(ReceivePage, VirtAddr, DataVar);
			if (EepromStatus != FLASH_COMPLETE)
			{
				return EepromStatus;
			}
		}
	}

	/* Commit the complete new page before erasing its predecessor. */
	return EE_FinalizeReceivePageTransfer(ReceivePage);
}

bool EE_HasPendingTransfer(void)
{
	uint32_t p0 = PAGE0_BASE_ADDRESS;
	return (uint16_t)ee_read32(p0) == RECEIVE_DATA ||
			(uint16_t)ee_read32(p0 + PAGE_SIZE) == RECEIVE_DATA;
}

/**
 * @brief  Restore the pages to a known good state in case of page's status
 *   corruption after a power loss.
 * @param  None.
 * @retval - Flash error code: on write Flash error
 *         - FLASH_COMPLETE: on success
 */
uint16_t EE_Init(void)
{
	uint32_t p0 = PAGE0_BASE_ADDRESS;
	uint32_t h0 = ee_read32(p0);
	uint32_t h1 = ee_read32(p0 + PAGE_SIZE);
	uint16_t PageStatus0 = (uint16_t)h0;
	uint16_t PageStatus1 = (uint16_t)h1;

	/* Deliberately keep the page header to a single status + 16-bit generation
	 * word without extra header integrity machinery. A reset mid-erase of the
	 * superseded page can in theory tear its header bits (0 -> 1) so its
	 * generation lands at valid_gen +/- 1; non-adjacent generations or missing
	 * valid headers format PAGE0 so EEPROM never stays wedged unwritable. */
	if (PageStatus0 == VALID_PAGE && PageStatus1 == VALID_PAGE)
	{
		int16_t diff = (int16_t)((h0 >> 16) - (h1 >> 16));
		if (diff == 1 || diff == -1)
		{
			return EE_ErasePageIfNotEmpty((diff > 0) ? PAGE1 : PAGE0);
		}
	}
	else if (PageStatus0 == VALID_PAGE || PageStatus1 == VALID_PAGE)
	{
		uint16_t other = (PageStatus0 == VALID_PAGE) ? PAGE1 : PAGE0;
		uint16_t other_status = (other == PAGE1) ? PageStatus1 : PageStatus0;
		uint16_t valid_gen = (uint16_t)(((other == PAGE1) ? h0 : h1) >> 16);
		uint16_t other_gen = (uint16_t)(((other == PAGE1) ? h1 : h0) >> 16);
		if (other_status == RECEIVE_DATA && (uint16_t)(other_gen - valid_gen) == 1U)
		{
			return EE_RecoverPageTransfer(other);
		}
		return EE_ErasePageIfNotEmpty(other);
	}

	uint16_t Status = EE_ErasePageIfNotEmpty(PAGE0);
	return (Status != FLASH_COMPLETE) ? Status : EE_FinalizeReceivePageTransfer(PAGE0);
}

/**
 * @brief  Returns the last stored variable data, if found, which correspond to
 *   the passed virtual address
 * @param  VirtAddress: Variable virtual address
 * @param  Data: Pointer receiving the read variable value
 * @retval Success or error status:
 *           - 0: if variable was found
 *           - 1: if the variable was not found
 *           - NO_VALID_PAGE: if no valid page was found.
 */
uint16_t EE_ReadVariable(uint16_t VirtAddress, uint16_t* Data)
{
	if ((uint16_t)(VirtAddress + 1U) <= 1U || Data == NULL)
	{
		return NO_VALID_PAGE;
	}
	uint16_t ValidPage = EE_FindPage(false);
	if (ValidPage == NO_VALID_PAGE)
	{
		return NO_VALID_PAGE;
	}

	return EE_ReadVariableFromPage(ValidPage, VirtAddress, Data);
}

static uint32_t EE_GetFreeSlots(void)
{
	/* A RECEIVE_DATA page is not a safe write target until recovery finishes. */
	uint16_t ValidPage = EE_FindPage(true);
	return (ValidPage == NO_VALID_PAGE) ? 0U : EE_ScanPageFreeSlots(ValidPage, NULL);
}

/**
 * @brief  Recover any pending transfer and compact if needed to ensure space
 *         for needed halfwords. Must only be called with flash unlocked inside
 *         a motor-safe maintenance window.
 */
uint16_t EE_PrepareWrite(uint32_t needed)
{
	if (EE_FindPage(true) == NO_VALID_PAGE)
	{
		uint16_t Status = EE_Init();
		if (Status != FLASH_COMPLETE)
		{
			return Status;
		}
	}
	if (needed == 0U || EE_GetFreeSlots() >= needed)
	{
		return FLASH_COMPLETE;
	}
	uint16_t NewPage;
	uint16_t Status = EE_StartPageTransfer(&NewPage);
	if (Status == FLASH_COMPLETE)
	{
		Status = EE_RecoverPageTransfer(NewPage);
	}
	if (Status != FLASH_COMPLETE)
	{
		return Status;
	}
	return (EE_GetFreeSlots() >= needed) ? FLASH_COMPLETE : PAGE_FULL;
}

/**
 * @brief  Writes/updates a variable in EEPROM without triggering a page
 *         transfer or sector erase. Unchanged values return FLASH_COMPLETE
 *         without programming flash; callers must call EE_PrepareWrite()
 *         inside flash maintenance first.
 */
uint16_t EE_WriteVariable(uint16_t VirtAddress, uint16_t Data)
{
	if ((uint16_t)(VirtAddress + 1U) <= 1U)
	{
		return FLASH_ERROR_PROGRAM;
	}

	uint16_t ValidPage = EE_FindPage(true);
	if (ValidPage == NO_VALID_PAGE)
	{
		return NO_VALID_PAGE;
	}

	uint16_t data_old;
	if (EE_ReadVariableFromPage(ValidPage, VirtAddress, &data_old) == 0U && data_old == Data)
	{
		return FLASH_COMPLETE;
	}

	return EE_VerifyPageFullWriteVariable(ValidPage, VirtAddress, Data);
}

/**
 * @brief  Find valid Page for read or non-transfer write operation.
 * @retval Valid page number (PAGE0 or PAGE1) or NO_VALID_PAGE if neither or
 *         both pages are marked VALID_PAGE.
 */
static __attribute__((noinline)) uint16_t EE_FindPage(bool reject_pending)
{
	uint32_t p0 = PAGE0_BASE_ADDRESS;
	uint16_t PageStatus0 = (uint16_t)ee_read32(p0);
	uint16_t PageStatus1 = (uint16_t)ee_read32(p0 + PAGE_SIZE);

	/* Ambiguous (both VALID_PAGE) or missing valid page until EE_Init recovers. */
	if ((PageStatus0 == VALID_PAGE) == (PageStatus1 == VALID_PAGE))
	{
		return NO_VALID_PAGE;
	}
	if (reject_pending && (PageStatus0 == RECEIVE_DATA || PageStatus1 == RECEIVE_DATA))
	{
		return NO_VALID_PAGE;
	}

	return (PageStatus0 == VALID_PAGE) ? PAGE0 : PAGE1;
}

/**
 * @brief  Verify if Page is full and write variable in EEPROM.
 */
static uint16_t EE_VerifyPageFullWriteVariable(uint16_t Page, uint16_t VirtAddress, uint16_t Data)
{
	uint32_t Address;
	if (EE_ScanPageFreeSlots(Page, &Address) == 0U)
	{
		return PAGE_FULL;
	}

	FLASH_Status FlashStatus = FLASH_ProgramHalfWord(Address, Data);
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}
	return FLASH_ProgramHalfWord(Address + 2U, VirtAddress);
}

/**
 * @brief  Prepares the alternate sector as RECEIVE_DATA with generation + 1.
 * @retval PAGE0/PAGE1 on success, or negative flash error code on failure.
 */
static uint16_t EE_StartPageTransfer(uint16_t *new_page_out)
{
	uint16_t ValidPage = EE_FindPage(false);
	if (ValidPage == NO_VALID_PAGE)
	{
		return NO_VALID_PAGE;
	}

	uint16_t NewPage = (uint16_t)(ValidPage ^ 1U);
	uint16_t FlashStatus = EE_ErasePageIfNotEmpty(NewPage);
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	/* Record monotonically increasing generation and mark RECEIVE_DATA */
	uint32_t NewPageAddress = EE_PageBaseAddress(NewPage);
	uint16_t NextGen = (uint16_t)((ee_read32(EE_PageBaseAddress(ValidPage)) >> 16) + 1U);
	FlashStatus = FLASH_ProgramHalfWord(NewPageAddress + 2U, NextGen);
	if (FlashStatus == FLASH_COMPLETE)
	{
		FlashStatus = FLASH_ProgramHalfWord(NewPageAddress, RECEIVE_DATA);
	}
	if (FlashStatus == FLASH_COMPLETE)
	{
		*new_page_out = NewPage;
	}
	return FlashStatus;
}

/*
 * Erase flash page if it is not already erased. This is to save write cycles and
 * prevent the memory from getting erased in case of unstable voltage at boot.
 */
static uint16_t EE_ErasePageIfNotEmpty(uint16_t Page)
{
	if (ee_read32(EE_PageBaseAddress(Page)) == 0xFFFFFFFFU &&
			EE_ScanPageFreeSlots(Page, NULL) == EE_TOTAL_SLOTS)
	{
		return FLASH_COMPLETE;
	}

	uint32_t acr = eeprom_dcache_suspend();
	uint16_t Status = FLASH_EraseSector((Page == PAGE0) ? PAGE0_ID : PAGE1_ID, VOLTAGE_RANGE);
	eeprom_dcache_resume(acr);
	return Status;
}

/**
 * @}
 */

/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
