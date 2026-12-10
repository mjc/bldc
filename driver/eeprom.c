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

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("Os")
#endif

/* Includes ------------------------------------------------------------------*/
#include "eeprom.h"
#include "flash_helper.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/

/* Global variable used to store variable value in read sequence */
uint16_t DataVar = 0;

/* Virtual address defined by the user: 0x0000 and 0xFFFF are reserved. */
extern uint16_t VirtAddVarTab[NB_OF_VAR];

/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/
static FLASH_Status EE_Format(void);
static uint16_t EE_RecoverDualValidPages(void);
static uint16_t EE_FindValidPage(uint8_t Operation);
static uint32_t EE_PageBaseAddress(uint16_t Page);
static uint16_t EE_ReadVariableFromPage(uint16_t Page, uint16_t VirtAddress, uint16_t *Data);
static uint16_t EE_VerifyPageFullWriteVariable(uint16_t VirtAddress, uint16_t Data);
static uint16_t EE_TransferToNewPage(uint16_t SkipVirtAddress, bool has_new_var, uint16_t NewData);
static uint16_t EE_EraseSectorIfNotEmpty(uint32_t FLASH_Sector, uint8_t VoltageRange);

static bool EE_IsKnownPageStatus(uint16_t status)
{
	return status == ERASED || status == RECEIVE_DATA || status == VALID_PAGE;
}

static uint16_t EE_FinalizeReceivePageTransfer(uint16_t ReceivePage, uint32_t OldPageId)
{
	uint16_t Status = EE_EraseSectorIfNotEmpty(OldPageId, VOLTAGE_RANGE);
	if (Status != FLASH_COMPLETE)
	{
		return Status;
	}

	return FLASH_ProgramHalfWord(EE_PageBaseAddress(ReceivePage), VALID_PAGE);
}

static uint32_t EE_PageBaseAddress(uint16_t Page)
{
	return (uint32_t)(EEPROM_START_ADDRESS + (uint32_t)(Page * PAGE_SIZE));
}

static uint16_t EE_ReadVariableFromPage(uint16_t Page, uint16_t VirtAddress, uint16_t *Data)
{
	uint32_t PageStartAddress = EE_PageBaseAddress(Page);
	uint32_t Address = (uint32_t)((EEPROM_START_ADDRESS - 2U) + (uint32_t)((1U + Page) * PAGE_SIZE));

	while (Address > (PageStartAddress + 2U))
	{
		if (EE_FLASH_READ16(Address) == VirtAddress)
		{
			*Data = EE_FLASH_READ16(Address - 2U);
			return 0;
		}
		Address -= 4U;
	}

	return 1;
}

static uint16_t EE_RecoverPageTransfer(uint16_t ReceivePage, uint16_t ValidPage, uint32_t ValidPageId)
{
	uint16_t Existing = 0;

	/* Copy any live variables from ValidPage not already present in ReceivePage.
	 * Checking ReceivePage first makes recovery idempotent across repeated power
	 * losses during either EE_PageTransfer() or EE_Compact() and preserves any
	 * triggering new variable already written at ReceivePage + 4. */
	for (uint16_t VarIdx = 0; VarIdx < NB_OF_VAR; VarIdx++)
	{
		uint16_t VirtAddr = VirtAddVarTab[VarIdx];
		if (VirtAddr == 0U || VirtAddr == 0xFFFFU)
		{
			continue;
		}
		if (EE_ReadVariableFromPage(ReceivePage, VirtAddr, &Existing) == 0U)
		{
			continue;
		}
		if (EE_ReadVariableFromPage(ValidPage, VirtAddr, &DataVar) == 0U)
		{
			uint16_t EepromStatus = EE_VerifyPageFullWriteVariable(VirtAddr, DataVar);
			if (EepromStatus != FLASH_COMPLETE)
			{
				return EepromStatus;
			}
		}
	}

	/* Erase the old valid page before marking ReceivePage valid so power loss
	 * can never leave both pages marked VALID_PAGE. */
	uint16_t FlashStatus = EE_EraseSectorIfNotEmpty(ValidPageId, VOLTAGE_RANGE);
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	return FLASH_ProgramHalfWord(EE_PageBaseAddress(ReceivePage), VALID_PAGE);
}

bool EE_HasPendingTransfer(void)
{
	return EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == RECEIVE_DATA ||
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == RECEIVE_DATA;
}

/**
 * @brief  Finish a page transfer left pending by an earlier flash error.
 * @note   Must be called only inside a motor-safe flash maintenance window
 *         with flash unlocked. A transfer error can leave one page marked
 *         RECEIVE_DATA while the old page remains VALID_PAGE; writes must not
 *         target that receiving page until it has been recovered.
 */
uint16_t EE_RecoverPending(void)
{
	if (!EE_HasPendingTransfer())
	{
		return FLASH_COMPLETE;
	}

	return EE_Init();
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
	uint16_t PageStatus0 = 6, PageStatus1 = 6;
	uint16_t FlashStatus;

	/* Get Page0 status */
	PageStatus0 = EE_FLASH_READ16(PAGE0_BASE_ADDRESS);
	/* Get Page1 status */
	PageStatus1 = EE_FLASH_READ16(PAGE1_BASE_ADDRESS);

	/* A reset during sector erase can leave an unrecognized header. If the
	 * other page is valid, keep it and erase only the damaged page. If the other
	 * page is RECEIVE_DATA, the old-page erase had started only after its copy
	 * completed, so finish that transfer without reading the damaged old page. */
	if (PageStatus0 == VALID_PAGE && !EE_IsKnownPageStatus(PageStatus1))
	{
		return EE_EraseSectorIfNotEmpty(PAGE1_ID, VOLTAGE_RANGE);
	}
	if (PageStatus1 == VALID_PAGE && !EE_IsKnownPageStatus(PageStatus0))
	{
		return EE_EraseSectorIfNotEmpty(PAGE0_ID, VOLTAGE_RANGE);
	}
	if (PageStatus0 == RECEIVE_DATA && !EE_IsKnownPageStatus(PageStatus1))
	{
		return EE_FinalizeReceivePageTransfer(PAGE0, PAGE1_ID);
	}
	if (PageStatus1 == RECEIVE_DATA && !EE_IsKnownPageStatus(PageStatus0))
	{
		return EE_FinalizeReceivePageTransfer(PAGE1, PAGE0_ID);
	}

	/* Check for invalid header states and repair if necessary */
	switch (PageStatus0)
	{
	case ERASED:
		if (PageStatus1 == VALID_PAGE) /* Page0 erased, Page1 valid */
		{
			FlashStatus = EE_EraseSectorIfNotEmpty(PAGE0_ID, VOLTAGE_RANGE);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else if (PageStatus1 == RECEIVE_DATA) /* Page0 erased, Page1 receive */
		{
			FlashStatus = EE_EraseSectorIfNotEmpty(PAGE0_ID, VOLTAGE_RANGE);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
			FlashStatus = FLASH_ProgramHalfWord(PAGE1_BASE_ADDRESS, VALID_PAGE);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else if (PageStatus1 == ERASED) /* First EEPROM access */
		{
			FlashStatus = EE_Format();
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else
		{
			FlashStatus = EE_Format();
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		break;

	case RECEIVE_DATA:
		if (PageStatus1 == VALID_PAGE) /* Page0 receive, Page1 valid */
		{
			FlashStatus = EE_RecoverPageTransfer(PAGE0, PAGE1, PAGE1_ID);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else if (PageStatus1 == ERASED) /* Page0 receive, Page1 erased */
		{
			FlashStatus = EE_EraseSectorIfNotEmpty(PAGE1_ID, VOLTAGE_RANGE);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
			FlashStatus = FLASH_ProgramHalfWord(PAGE0_BASE_ADDRESS, VALID_PAGE);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else
		{
			FlashStatus = EE_Format();
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		break;

	case VALID_PAGE:
		if (PageStatus1 == VALID_PAGE)
		{
			FlashStatus = EE_RecoverDualValidPages();
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else if (PageStatus1 == ERASED) /* Page0 valid, Page1 erased */
		{
			FlashStatus = EE_EraseSectorIfNotEmpty(PAGE1_ID, VOLTAGE_RANGE);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else if (PageStatus1 == RECEIVE_DATA) /* Page0 valid, Page1 receive */
		{
			FlashStatus = EE_RecoverPageTransfer(PAGE1, PAGE0, PAGE0_ID);
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		else
		{
			FlashStatus = EE_Format();
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
		}
		break;

	default:
		FlashStatus = EE_Format();
		if (FlashStatus != FLASH_COMPLETE)
		{
			return FlashStatus;
		}
		break;
	}

	return FLASH_COMPLETE;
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
	uint16_t ValidPage = EE_FindValidPage(READ_FROM_VALID_PAGE);
	if (ValidPage == NO_VALID_PAGE)
	{
		return NO_VALID_PAGE;
	}

	return EE_ReadVariableFromPage(ValidPage, VirtAddress, Data);
}

/**
 * @brief  Returns the total number of 4-byte append slots in an EEPROM page.
 */
uint32_t EE_GetTotalSlots(void)
{
	return EE_TOTAL_SLOTS;
}

/**
 * @brief  Returns the number of free 4-byte append slots in the active page.
 *         Returns 0 if no valid page exists or a transfer is pending recovery.
 */
uint32_t EE_GetFreeSlots(void)
{
	/* A RECEIVE_DATA page is not a safe write target until recovery finishes. */
	if (EE_HasPendingTransfer())
	{
		return 0U;
	}

	uint16_t ValidPage = EE_FindValidPage(WRITE_IN_VALID_PAGE);
	if (ValidPage == NO_VALID_PAGE)
	{
		return 0U;
	}

	uint32_t PageStartAddress = EE_PageBaseAddress(ValidPage);
	uint32_t PageLimitAddress = PageStartAddress + PAGE_SIZE;
	uint32_t FreeSlots = 0U;

	for (uint32_t Address = PageStartAddress + 4U; Address < PageLimitAddress; Address += 4U)
	{
		if (EE_FLASH_READ32(Address) == 0xFFFFFFFFU)
		{
			FreeSlots++;
		}
	}

	return FreeSlots;
}

/**
 * @brief  Preflight check: returns true if the active page can append at least
 *         num_halfwords records without triggering a page transfer / sector erase.
 */
bool EE_HasSpaceFor(uint32_t num_halfwords)
{
	return EE_GetFreeSlots() >= num_halfwords;
}

/**
 * @brief  Writes/updates a variable in EEPROM without ever triggering a page
 *         transfer or sector erase. Unchanged values return FLASH_COMPLETE
 *         without programming flash; insufficient capacity returns PAGE_FULL.
 *         A pending page transfer returns NO_VALID_PAGE and must be recovered
 *         with EE_RecoverPending() inside flash maintenance first.
 */
uint16_t EE_WriteVariableNoTransfer(uint16_t VirtAddress, uint16_t Data)
{
	if (VirtAddress == 0U || VirtAddress == 0xFFFFU)
	{
		return FLASH_ERROR_PROGRAM;
	}
	if (EE_HasPendingTransfer())
	{
		/* This API promises no transfer/erase; require the caller to recover first. */
		return NO_VALID_PAGE;
	}

	uint16_t data_old = 0;
	if (EE_ReadVariable(VirtAddress, &data_old) == 0U)
	{
		if (data_old == Data)
		{
			return FLASH_COMPLETE;
		}
	}

	return EE_VerifyPageFullWriteVariable(VirtAddress, Data);
}

/**
 * @brief  Explicitly compacts the active EEPROM page into the alternate sector
 *         and erases the old sector. Must only be invoked inside a motor-safe
 *         flash maintenance window with flash unlocked.
 */
uint16_t EE_Compact(void)
{
	if (EE_HasPendingTransfer())
	{
		/* Recovery itself compacts the receiving page into a valid page. */
		return EE_RecoverPending();
	}

	return EE_TransferToNewPage(0U, false, 0U);
}

/**
 * @brief  Writes/updates variable data in EEPROM (legacy convenience wrapper
 *         that falls back to page transfer on PAGE_FULL).
 */
uint16_t EE_WriteVariable(uint16_t VirtAddress, uint16_t Data)
{
	if (VirtAddress == 0U || VirtAddress == 0xFFFFU)
	{
		return FLASH_ERROR_PROGRAM;
	}

	uint16_t RecoveryStatus = EE_RecoverPending();
	if (RecoveryStatus != FLASH_COMPLETE)
	{
		return RecoveryStatus;
	}

	uint16_t Status = EE_WriteVariableNoTransfer(VirtAddress, Data);

	if (Status == PAGE_FULL)
	{
		Status = EE_TransferToNewPage(VirtAddress, true, Data);
	}

	return Status;
}

static void EE_CountPageMetrics(uint16_t PageIdx, uint32_t *live_vars, uint32_t *used_slots)
{
	uint32_t base = EE_PageBaseAddress(PageIdx);
	uint32_t limit = base + PAGE_SIZE;
	uint32_t used = 0U;
	for (uint32_t addr = base + 4U; addr < limit; addr += 4U)
	{
		if (EE_FLASH_READ32(addr) != 0xFFFFFFFFU)
		{
			used++;
		}
	}

	uint32_t live = 0U;
	uint16_t val = 0U;
	for (uint32_t i = 0U; i < NB_OF_VAR; i++)
	{
		uint16_t va = VirtAddVarTab[i];
		if (va != 0U && va != 0xFFFFU && EE_ReadVariableFromPage(PageIdx, va, &val) == 0U)
		{
			live++;
		}
	}

	*live_vars = live;
	*used_slots = used;
}

static uint16_t EE_RecoverDualValidPages(void)
{
	uint32_t live0 = 0U, used0 = 0U;
	uint32_t live1 = 0U, used1 = 0U;
	EE_CountPageMetrics(PAGE0, &live0, &used0);
	EE_CountPageMetrics(PAGE1, &live1, &used1);

	if (used0 == 0U && used1 == 0U)
	{
		return EE_Format();
	}

	/* Keep the page with more live variables; if both hold complete sets
	 * (e.g. legacy transfer marked NewPage VALID before erasing OldPage),
	 * keep the more compact page and erase the older redundant sector. */
	uint32_t discard_id = PAGE1_ID;
	if (live1 > live0 || (live1 == live0 && used1 < used0))
	{
		discard_id = PAGE0_ID;
	}
	if (live0 == 0U && live1 == 0U)
	{
		discard_id = (used1 > used0) ? PAGE0_ID : PAGE1_ID;
	}

	return EE_EraseSectorIfNotEmpty(discard_id, VOLTAGE_RANGE);
}

/**
 * @brief  Erases PAGE and PAGE1 and writes VALID_PAGE header to PAGE
 * @param  None
 * @retval Status of the last operation (Flash write or erase) done during
 *         EEPROM formating
 */
static FLASH_Status EE_Format(void)
{
	FLASH_Status FlashStatus = FLASH_COMPLETE;

	/* Erase Page0 */
	FlashStatus = EE_EraseSectorIfNotEmpty(PAGE0_ID, VOLTAGE_RANGE);

	/* If erase operation was failed, a Flash error code is returned */
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	/* Set Page0 as valid page: Write VALID_PAGE at Page0 base address */
	FlashStatus = FLASH_ProgramHalfWord(PAGE0_BASE_ADDRESS, VALID_PAGE);

	/* If program operation was failed, a Flash error code is returned */
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	/* Erase Page1 */
	FlashStatus = EE_EraseSectorIfNotEmpty(PAGE1_ID, VOLTAGE_RANGE);

	/* Return Page1 erase operation status */
	return FlashStatus;
}

/**
 * @brief  Find valid Page for write or read operation
 * @param  Operation: operation to achieve on the valid page.
 *   This parameter can be one of the following values:
 *     @arg READ_FROM_VALID_PAGE: read operation from valid page
 *     @arg WRITE_IN_VALID_PAGE: write operation from valid page
 * @retval Valid page number (PAGE or PAGE1) or NO_VALID_PAGE in case
 *   of no valid page was found
 */
static uint16_t EE_FindValidPage(uint8_t Operation)
{
	uint16_t PageStatus0 = 6, PageStatus1 = 6;

	/* Get Page0 actual status */
	PageStatus0 = EE_FLASH_READ16(PAGE0_BASE_ADDRESS);

	/* Get Page1 actual status */
	PageStatus1 = EE_FLASH_READ16(PAGE1_BASE_ADDRESS);

	/* Both pages marked VALID_PAGE (legacy power loss) is ambiguous until EE_Init recovers. */
	if (PageStatus0 == VALID_PAGE && PageStatus1 == VALID_PAGE)
	{
		return NO_VALID_PAGE;
	}

	/* Write or read operation */
	switch (Operation)
	{
	case WRITE_IN_VALID_PAGE:   /* ---- Write operation ---- */
		if (PageStatus1 == VALID_PAGE)
		{
			/* Page0 receiving data */
			if (PageStatus0 == RECEIVE_DATA)
			{
				return PAGE0;         /* Page0 valid */
			}
			else
			{
				return PAGE1;         /* Page1 valid */
			}
		}
		else if (PageStatus0 == VALID_PAGE)
		{
			/* Page1 receiving data */
			if (PageStatus1 == RECEIVE_DATA)
			{
				return PAGE1;         /* Page1 valid */
			}
			else
			{
				return PAGE0;         /* Page0 valid */
			}
		}
		else
		{
			return NO_VALID_PAGE;   /* No valid Page */
		}

	case READ_FROM_VALID_PAGE:  /* ---- Read operation ---- */
		if (PageStatus0 == VALID_PAGE)
		{
			return PAGE0;           /* Page0 valid */
		}
		else if (PageStatus1 == VALID_PAGE)
		{
			return PAGE1;           /* Page1 valid */
		}
		else
		{
			return NO_VALID_PAGE ;  /* No valid Page */
		}

	default:
		return PAGE0;             /* Page0 valid */
	}
}

/**
 * @brief  Verify if active page is full and Writes variable in EEPROM.
 * @param  VirtAddress: 16 bit virtual address of the variable
 * @param  Data: 16 bit data to be written as variable value
 * @retval Success or error status:
 *           - FLASH_COMPLETE: on success
 *           - PAGE_FULL: if valid page is full
 *           - NO_VALID_PAGE: if no valid page was found
 *           - Flash error code: on write Flash error
 */
static uint16_t EE_VerifyPageFullWriteVariable(uint16_t VirtAddress, uint16_t Data)
{
	FLASH_Status FlashStatus = FLASH_COMPLETE;
	uint16_t ValidPage = PAGE0;
	uint32_t Address = EEPROM_START_ADDRESS, PageEndAddress = EEPROM_START_ADDRESS+PAGE_SIZE;

	/* Get valid Page for write operation */
	ValidPage = EE_FindValidPage(WRITE_IN_VALID_PAGE);

	/* Check if there is no valid page */
	if (ValidPage == NO_VALID_PAGE)
	{
		return  NO_VALID_PAGE;
	}

	/* Get the valid Page start Address (skip 4-byte page status header) */
	Address = EE_PageBaseAddress(ValidPage) + 4U;

	/* Get the valid Page end Address */
	PageEndAddress = EE_PageBaseAddress(ValidPage) + PAGE_SIZE;

	/* Check each active page address starting from beginning */
	while (Address < PageEndAddress)
	{
		/* Verify if Address and Address+2 contents are 0xFFFFFFFF */
		if (EE_FLASH_READ32(Address) == 0xFFFFFFFFU)
		{
			/* Set variable data */
			FlashStatus = FLASH_ProgramHalfWord(Address, Data);
			/* If program operation was failed, a Flash error code is returned */
			if (FlashStatus != FLASH_COMPLETE)
			{
				return FlashStatus;
			}
			/* Set variable virtual address */
			FlashStatus = FLASH_ProgramHalfWord(Address + 2U, VirtAddress);
			/* Return program operation status */
			return FlashStatus;
		}
		else
		{
			/* Next address location */
			Address += 4U;
		}
	}

	/* Return PAGE_FULL in case the valid page is full */
	return PAGE_FULL;
}

/**
 * @brief  Transfers all live variables from the active VALID_PAGE into the
 *         alternate sector, optionally writing a new variable first, then
 *         erases the old page and marks the new page VALID_PAGE.
 */
static uint16_t EE_TransferToNewPage(uint16_t SkipVirtAddress, bool has_new_var, uint16_t NewData)
{
	FLASH_Status FlashStatus = FLASH_COMPLETE;
	uint32_t NewPageAddress = EEPROM_START_ADDRESS;
	uint32_t OldPageId = 0;
	uint32_t NewPageId = 0;
	uint16_t ValidPage = EE_FindValidPage(READ_FROM_VALID_PAGE);

	if (ValidPage == PAGE1)       /* Page1 valid -> compact into Page0 */
	{
		NewPageAddress = PAGE0_BASE_ADDRESS;
		NewPageId = PAGE0_ID;
		OldPageId = PAGE1_ID;
	}
	else if (ValidPage == PAGE0)  /* Page0 valid -> compact into Page1 */
	{
		NewPageAddress = PAGE1_BASE_ADDRESS;
		NewPageId = PAGE1_ID;
		OldPageId = PAGE0_ID;
	}
	else
	{
		return NO_VALID_PAGE;
	}

	/* Ensure target sector is clean (no-op if already erased) */
	FlashStatus = EE_EraseSectorIfNotEmpty(NewPageId, VOLTAGE_RANGE);
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	/* Mark the new page as RECEIVE_DATA */
	FlashStatus = FLASH_ProgramHalfWord(NewPageAddress, RECEIVE_DATA);
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	/* Optionally write the triggering variable first */
	if (has_new_var)
	{
		uint16_t EepromStatus = EE_VerifyPageFullWriteVariable(SkipVirtAddress, NewData);
		if (EepromStatus != FLASH_COMPLETE)
		{
			return EepromStatus;
		}
	}

	/* Transfer all other live variables from ValidPage to the receiving page */
	for (uint16_t VarIdx = 0; VarIdx < NB_OF_VAR; VarIdx++)
	{
		uint16_t VirtAddr = VirtAddVarTab[VarIdx];
		if (VirtAddr == 0U || VirtAddr == 0xFFFFU)
		{
			continue;
		}
		if (has_new_var && VirtAddr == SkipVirtAddress)
		{
			continue;
		}
		if (EE_ReadVariableFromPage(ValidPage, VirtAddr, &DataVar) == 0U)
		{
			uint16_t EepromStatus = EE_VerifyPageFullWriteVariable(VirtAddr, DataVar);
			if (EepromStatus != FLASH_COMPLETE)
			{
				return EepromStatus;
			}
		}
	}

	/* Erase the old page before marking the new page VALID_PAGE */
	FlashStatus = EE_EraseSectorIfNotEmpty(OldPageId, VOLTAGE_RANGE);
	if (FlashStatus != FLASH_COMPLETE)
	{
		return FlashStatus;
	}

	/* Mark new page as VALID_PAGE */
	return FLASH_ProgramHalfWord(NewPageAddress, VALID_PAGE);
}

/*
 * Erase flash page if it is not already erased. This is to save write cycles and
 * prevent the memory from getting erased in case of unstable voltage at boot.
 */
static uint16_t EE_EraseSectorIfNotEmpty(uint32_t FLASH_Sector, uint8_t VoltageRange) {
	uint8_t *addr = flash_helper_get_sector_address(FLASH_Sector);

	for (unsigned int i = 0;i < PAGE_SIZE;i++) {
		if (addr[i] != 0xFF) {
			uint16_t Status = FLASH_EraseSector(FLASH_Sector, VoltageRange);
			FunctionalState data_cache_enabled = (FLASH->ACR & FLASH_ACR_DCEN) ? ENABLE : DISABLE;
			FLASH_DataCacheCmd(DISABLE);
			FLASH_DataCacheReset();
			FLASH->ACR &= ~FLASH_ACR_DCRST;
			if (data_cache_enabled == ENABLE) {
				FLASH_DataCacheCmd(ENABLE);
			}
			return Status;
		}
	}

	return FLASH_COMPLETE;
}

/**
 * @}
 */

/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
