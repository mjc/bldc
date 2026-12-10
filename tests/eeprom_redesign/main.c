/*
 * Host regression tests for redesigned driver/eeprom.c:
 *  - Real 32 KB NOR flash physics (Sector 1 + Sector 2, 1->0 programming only)
 *  - Preflight capacity queries (EE_GetTotalSlots, EE_GetFreeSlots, EE_HasSpaceFor)
 *  - Non-transferring appends (EE_WriteVariableNoTransfer) & unchanged skips
 *  - Explicit compaction (EE_Compact) separating sector erases from fast appends
 *  - Idempotent EE_Init() recovery across repeated mid-compaction / mid-transfer
 *    power losses, plus retry after transient flash error
 *  - Simulated conf_general skip-unchanged preflight and upfront compaction
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "eeprom.h"
#include "flash_helper.h"

mock_pwr_t mock_pwr = { 0 };
mock_flash_regs_t mock_flash_regs = { 0 };

/* Simulated 32 KB NOR flash backing PAGE0 (Sector 1) and PAGE1 (Sector 2) */
static uint8_t g_flash[2U * PAGE_SIZE];
static bool g_flash_unlocked = true;
static uint32_t g_program_calls = 0;
static uint32_t g_erase_calls = 0;
static uint32_t g_nor_violation_errors = 0;
static uint32_t g_oob_errors = 0;
static int32_t g_fail_after_programs = -1;
static bool g_fail_next_erase = false;
static int32_t g_partial_erase_attempt = -1;
static uint32_t g_erase_attempts = 0;
static uint32_t g_data_cache_reset_calls = 0;

uint16_t VirtAddVarTab[NB_OF_VAR];

static int g_failures = 0;
#define CHECK(cond, fmt, ...) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: " fmt "\n", __func__, __LINE__, ##__VA_ARGS__); \
		g_failures++; \
	} \
} while (0)

static bool flash_addr_to_offset(uint32_t addr, uint32_t size, uint32_t *off_out) {
	if (addr < EEPROM_START_ADDRESS) {
		return false;
	}
	uint32_t off = addr - EEPROM_START_ADDRESS;
	if (off + size > sizeof(g_flash)) {
		return false;
	}
	*off_out = off;
	return true;
}

uint16_t test_flash_read16(uint32_t addr) {
	uint32_t off = 0;
	if (!flash_addr_to_offset(addr, 2U, &off) || (off & 1U) != 0U) {
		g_oob_errors++;
		return 0xFFFFU;
	}
	uint16_t v = 0;
	memcpy(&v, &g_flash[off], sizeof(v));
	return v;
}

uint32_t test_flash_read32(uint32_t addr) {
	uint32_t off = 0;
	if (!flash_addr_to_offset(addr, 4U, &off) || (off & 3U) != 0U) {
		g_oob_errors++;
		return 0xFFFFFFFFU;
	}
	uint32_t v = 0;
	memcpy(&v, &g_flash[off], sizeof(v));
	return v;
}

uint8_t *flash_helper_get_sector_address(uint32_t fsector) {
	if (fsector == FLASH_Sector_1) {
		return &g_flash[0];
	}
	if (fsector == FLASH_Sector_2) {
		return &g_flash[PAGE_SIZE];
	}
	g_oob_errors++;
	return NULL;
}

FLASH_Status FLASH_EraseSector(uint32_t FLASH_Sector, uint8_t VoltageRange) {
	(void)VoltageRange;
	if (!g_flash_unlocked) {
		g_nor_violation_errors++;
		return FLASH_ERROR_WRP;
	}
	if (g_fail_next_erase) {
		g_fail_next_erase = false;
		return FLASH_ERROR_OPERATION;
	}
	uint8_t *base = flash_helper_get_sector_address(FLASH_Sector);
	if (base == NULL) {
		return FLASH_ERROR_OPERATION;
	}
	g_erase_attempts++;
	if ((int32_t)g_erase_attempts == g_partial_erase_attempt) {
		/* Model a reset during erase: the header is neither a valid nor erased
		 * marker, while part of the old contents has already disappeared. */
		uint16_t damaged_header = 0xA55AU;
		memcpy(base, &damaged_header, sizeof(damaged_header));
		memset(base + sizeof(damaged_header), 0xFF, PAGE_SIZE - sizeof(damaged_header));
		return FLASH_ERROR_OPERATION;
	}
	memset(base, 0xFF, PAGE_SIZE);
	g_erase_calls++;
	return FLASH_COMPLETE;
}

void FLASH_DataCacheCmd(FunctionalState NewState) {
	if (NewState == ENABLE) {
		mock_flash_regs.ACR |= FLASH_ACR_DCEN;
	} else {
		mock_flash_regs.ACR &= ~FLASH_ACR_DCEN;
	}
}

void FLASH_DataCacheReset(void) {
	mock_flash_regs.ACR |= FLASH_ACR_DCRST;
	g_data_cache_reset_calls++;
}

FLASH_Status FLASH_ProgramHalfWord(uint32_t Address, uint16_t Data) {
	if (!g_flash_unlocked) {
		g_nor_violation_errors++;
		return FLASH_ERROR_WRP;
	}
	if (g_fail_after_programs == 0) {
		return FLASH_ERROR_PROGRAM;
	}
	if (g_fail_after_programs > 0) {
		g_fail_after_programs--;
	}

	uint32_t off = 0;
	if (!flash_addr_to_offset(Address, 2U, &off) || (off & 1U) != 0U) {
		g_oob_errors++;
		return FLASH_ERROR_PGA;
	}

	uint16_t cur = 0;
	memcpy(&cur, &g_flash[off], sizeof(cur));
	/* STM32F4 NOR flash physics: programming can only clear 1 bits to 0 */
	if ((cur & Data) != Data) {
		g_nor_violation_errors++;
		return FLASH_ERROR_PROGRAM;
	}
	uint16_t next = (uint16_t)(cur & Data);
	memcpy(&g_flash[off], &next, sizeof(next));
	g_program_calls++;
	return FLASH_COMPLETE;
}

#include "../../driver/eeprom.c"

static void sim_reset(uint16_t num_vars) {
	memset(g_flash, 0xFF, sizeof(g_flash));
	memset(VirtAddVarTab, 0, sizeof(VirtAddVarTab));
	for (uint16_t i = 0; i < num_vars && i < NB_OF_VAR; i++) {
		VirtAddVarTab[i] = (uint16_t)(1000U + i);
	}
	g_flash_unlocked = true;
	g_program_calls = 0;
	g_erase_calls = 0;
	g_nor_violation_errors = 0;
	g_oob_errors = 0;
	g_fail_after_programs = -1;
	g_fail_next_erase = false;
	g_partial_erase_attempt = -1;
	g_erase_attempts = 0;
	g_data_cache_reset_calls = 0;
	mock_flash_regs.ACR = FLASH_ACR_DCEN;
}

static void test_format_and_preflight_capacity(void) {
	sim_reset(200);
	CHECK(EE_GetFreeSlots() == 0U, "unformatted EEPROM must report 0 free slots");
	CHECK(!EE_HasSpaceFor(1U), "unformatted EEPROM must not report space for 1 slot");

	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed on blank flash");
	CHECK(EE_GetTotalSlots() == EE_TOTAL_SLOTS, "unexpected total slots");
	CHECK(EE_GetTotalSlots() == 4095U, "expected 4095 slots per 16 KB page, got %u", EE_GetTotalSlots());
	CHECK(EE_GetFreeSlots() == 4095U, "expected 4095 free slots after format, got %u", EE_GetFreeSlots());
	CHECK(EE_HasSpaceFor(4095U), "formatted page must fit 4095 slots");
	CHECK(!EE_HasSpaceFor(4096U), "formatted page must not fit 4096 slots");
	CHECK(g_nor_violation_errors == 0U && g_oob_errors == 0U, "flash physics/OOB error");
}

static void test_skip_unchanged_and_no_hidden_transfer(void) {
	sim_reset(200);
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed");

	/* Reserved virtual addresses 0x0000 and 0xFFFF must be rejected. */
	CHECK(EE_WriteVariableNoTransfer(0U, 0x1234U) == FLASH_ERROR_PROGRAM,
			"zero virtual address must be rejected by no-transfer writer");
	CHECK(EE_WriteVariable(0U, 0x1234U) == FLASH_ERROR_PROGRAM,
			"zero virtual address must be rejected by legacy writer");
	CHECK(EE_WriteVariableNoTransfer(0xFFFFU, 0x1234U) == FLASH_ERROR_PROGRAM,
			"0xFFFF virtual address must be rejected");

	/* First write consumes 1 slot (2 halfword programs) */
	uint32_t progs_before = g_program_calls;
	CHECK(EE_WriteVariableNoTransfer(1000U, 0xABCDU) == FLASH_COMPLETE, "first append failed");
	CHECK(g_program_calls == progs_before + 2U, "expected 2 halfword programs");
	CHECK(EE_GetFreeSlots() == 4094U, "expected 4094 free slots, got %u", EE_GetFreeSlots());

	/* Writing identical value must skip flash programming completely */
	progs_before = g_program_calls;
	CHECK(EE_WriteVariableNoTransfer(1000U, 0xABCDU) == FLASH_COMPLETE, "unchanged write failed");
	CHECK(g_program_calls == progs_before, "unchanged write must perform 0 flash programs");
	CHECK(EE_GetFreeSlots() == 4094U, "unchanged write must not consume a slot");

	/* Fill the active page to 0 free slots using alternating writes on VA 1000 */
	uint16_t val = 1U;
	for (uint32_t i = 0; i < 4094U; i++) {
		CHECK(EE_WriteVariableNoTransfer(1000U, val) == FLASH_COMPLETE,
				"append failed at slot %u", i);
		val++;
	}
	CHECK(EE_GetFreeSlots() == 0U, "page should have 0 free slots, got %u", EE_GetFreeSlots());
	CHECK(!EE_HasSpaceFor(1U), "full page must report !EE_HasSpaceFor(1)");

	/* Next changed write via EE_WriteVariableNoTransfer MUST return PAGE_FULL
	 * with ZERO sector erases (no hidden EE_PageTransfer). */
	uint32_t erases_before = g_erase_calls;
	progs_before = g_program_calls;
	CHECK(EE_WriteVariableNoTransfer(1000U, val) == PAGE_FULL,
			"full page NoTransfer write must return PAGE_FULL");
	CHECK(g_erase_calls == erases_before, "NoTransfer must NEVER erase a sector");
	CHECK(g_program_calls == progs_before, "full page NoTransfer must not program flash");

	/* Unchanged write on full page still succeeds with zero flash ops */
	CHECK(EE_WriteVariableNoTransfer(1000U, (uint16_t)(val - 1U)) == FLASH_COMPLETE,
			"unchanged write on full page must still return FLASH_COMPLETE");
	CHECK(g_erase_calls == erases_before && g_program_calls == progs_before,
			"unchanged write on full page touched flash");
	CHECK(g_nor_violation_errors == 0U && g_oob_errors == 0U, "flash physics/OOB error");
}

static void test_explicit_compaction_and_bulk_reservation(void) {
	sim_reset(200);
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed");

	/* Populate 200 distinct live variables */
	for (uint16_t i = 0; i < 200U; i++) {
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + i), (uint16_t)(0x2000U + i)) == FLASH_COMPLETE,
				"initial write failed at %u", i);
	}
	/* Churn variable 1000 until only 100 free slots remain (< 160 needed for an 80-word Refloat save) */
	uint16_t churn = 1U;
	uint32_t churn_slots = EE_GetFreeSlots() - 100U;
	for (uint32_t i = 0; i < churn_slots; i++) {
		if (EE_WriteVariableNoTransfer(1000U, churn++) != FLASH_COMPLETE) {
			CHECK(false, "churn append failed at slot %u", i);
			return;
		}
	}
	uint16_t expected_va1000 = (uint16_t)(churn - 1U);
	CHECK(EE_GetFreeSlots() == 100U, "expected 100 free slots, got %u", EE_GetFreeSlots());
	CHECK(!EE_HasSpaceFor(160U), "100 free slots must not satisfy 160-slot reservation");

	/* Explicit compaction moves 200 live variables to PAGE1 and erases PAGE0 */
	uint32_t erases_before = g_erase_calls;
	CHECK(EE_Compact() == FLASH_COMPLETE, "EE_Compact failed");
	CHECK(g_erase_calls == erases_before + 1U, "expected exactly 1 sector erase during EE_Compact");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == ERASED, "old PAGE0 must be erased");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == VALID_PAGE, "new PAGE1 must be VALID_PAGE");
	CHECK(EE_GetFreeSlots() == EE_TOTAL_SLOTS - 200U,
			"expected %u free slots after compacting 200 live vars, got %u",
			EE_TOTAL_SLOTS - 200U, EE_GetFreeSlots());
	CHECK(EE_HasSpaceFor(160U), "compacted page must satisfy 160-slot reservation");

	/* Verify all 200 live variables survived compaction verbatim */
	uint16_t read_val = 0;
	CHECK(EE_ReadVariable(1000U, &read_val) == 0U && read_val == expected_va1000,
			"VA 1000 mismatch after compact: got 0x%04x expected 0x%04x", read_val, expected_va1000);
	for (uint16_t i = 1; i < 200U; i++) {
		CHECK(EE_ReadVariable((uint16_t)(1000U + i), &read_val) == 0U &&
				read_val == (uint16_t)(0x2000U + i),
				"VA %u mismatch after compact", 1000U + i);
	}

	/* Now append 160 halfwords (80 Refloat 32-bit vars) with ZERO sector erases */
	erases_before = g_erase_calls;
	for (uint16_t i = 0; i < 160U; i++) {
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + i), (uint16_t)(0x5000U + i)) == FLASH_COMPLETE,
				"reserved append %u failed", i);
	}
	CHECK(g_erase_calls == erases_before, "reserved appends must trigger 0 sector erases");
	CHECK(EE_GetFreeSlots() == EE_TOTAL_SLOTS - 360U, "unexpected free slots after 160 appends");
	CHECK(g_nor_violation_errors == 0U && g_oob_errors == 0U, "flash physics/OOB error");
}

static void test_legacy_write_variable_auto_transfer(void) {
	sim_reset(64);
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed");
	for (uint16_t i = 0; i < 64U; i++) {
		CHECK(EE_WriteVariable((uint16_t)(1000U + i), (uint16_t)(0x3000U + i)) == FLASH_COMPLETE,
				"init write failed");
	}
	uint16_t churn = 1U;
	uint32_t churn_slots = EE_GetFreeSlots();
	for (uint32_t i = 0; i < churn_slots; i++) {
		if (EE_WriteVariableNoTransfer(1000U, churn++) != FLASH_COMPLETE) {
			CHECK(false, "churn append failed at slot %u", i);
			return;
		}
	}
	CHECK(EE_GetFreeSlots() == 0U, "churn must fill the page before transfer");
	uint32_t erases_before = g_erase_calls;
	CHECK(EE_WriteVariable(1005U, 0xBEEFU) == FLASH_COMPLETE,
			"legacy EE_WriteVariable must auto-transfer on PAGE_FULL");
	CHECK(g_erase_calls == erases_before + 1U, "expected 1 erase on legacy auto-transfer");
	uint16_t v = 0;
	CHECK(EE_ReadVariable(1005U, &v) == 0U && v == 0xBEEFU, "triggering var lost on legacy transfer");
	CHECK(EE_ReadVariable(1000U, &v) == 0U && v == (uint16_t)(churn - 1U), "existing var lost");
	CHECK(EE_GetFreeSlots() == EE_TOTAL_SLOTS - 64U, "unexpected free slots after legacy transfer");
}

static void test_power_loss_recovery_idempotent(void) {
	/* 1. Repeated power loss mid-EE_Compact(): must recover with ZERO duplicate records */
	sim_reset(201);
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed");
	for (uint16_t i = 0; i < 200U; i++) {
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + i), (uint16_t)(0x4000U + i)) == FLASH_COMPLETE,
				"seed write failed");
	}

	/* Cut power after 1 (RECEIVE_DATA header) + 2*100 (100 variables) = 201 halfword programs */
	g_fail_after_programs = 201;
	CHECK(EE_Compact() == FLASH_ERROR_PROGRAM, "expected simulated power loss during EE_Compact");
	CHECK(EE_HasPendingTransfer(), "mid-compact power loss must report pending transfer");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE, "PAGE0 must stay VALID_PAGE on mid-compact power loss");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == RECEIVE_DATA, "PAGE1 must be RECEIVE_DATA");

	/* Reboot #1: cut power AGAIN midway through EE_Init() recovery after 50 more variables */
	g_fail_after_programs = 100;
	CHECK(EE_Init() == FLASH_ERROR_PROGRAM, "expected 2nd simulated power loss during EE_Init recovery");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE, "PAGE0 must still be VALID_PAGE");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == RECEIVE_DATA, "PAGE1 must still be RECEIVE_DATA");

	/* Reboot #2: power stable -> EE_Init() finishes recovery with ZERO duplicate records */
	g_fail_after_programs = -1;
	CHECK(EE_Init() == FLASH_COMPLETE, "final EE_Init recovery failed");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == ERASED, "PAGE0 must be erased after recovery");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == VALID_PAGE, "PAGE1 must be VALID_PAGE after recovery");
	CHECK(EE_GetFreeSlots() == EE_TOTAL_SLOTS - 200U,
			"repeated power-loss recovery duplicated records (free=%u, expected=%u)",
			EE_GetFreeSlots(), EE_TOTAL_SLOTS - 200U);
	for (uint16_t i = 0; i < 200U; i++) {
		uint16_t v = 0;
		CHECK(EE_ReadVariable((uint16_t)(1000U + i), &v) == 0U && v == (uint16_t)(0x4000U + i),
				"var %u corrupted across repeated power-loss recovery", i);
	}

	/* 2. Power loss mid-EE_PageTransfer(target_va, NEW_VAL): triggering NEW_VAL must survive */
	uint16_t churn = 1U;
	uint32_t churn_slots = EE_GetFreeSlots();
	for (uint32_t i = 0; i < churn_slots; i++) {
		if (EE_WriteVariableNoTransfer(1000U, churn++) != FLASH_COMPLETE) {
			CHECK(false, "churn append failed at slot %u", i);
			return;
		}
	}
	CHECK(EE_GetFreeSlots() == 0U, "churn must fill the page before transfer");
	/* Fail after RECEIVE_DATA (1) + triggering var (2) + 40 copied vars (80) = 83 programs */
	g_fail_after_programs = 83;
	CHECK(EE_WriteVariable(1050U, 0xCAFEU) == FLASH_ERROR_PROGRAM, "expected power loss mid-PageTransfer");
	g_fail_after_programs = -1;
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init recovery after mid-PageTransfer failed");
	uint16_t v = 0;
	CHECK(EE_ReadVariable(1050U, &v) == 0U && v == 0xCAFEU,
			"triggering new value 0xCAFE overwritten by stale value during EE_Init (got 0x%04x)", v);
	CHECK(EE_GetFreeSlots() == EE_TOTAL_SLOTS - 200U,
			"mid-PageTransfer recovery duplicated records (free=%u)", EE_GetFreeSlots());

	/* 3. Retry EE_Compact() in-place without reboot after a transient mid-compact error */
	g_fail_after_programs = 21; /* RECEIVE_DATA + 10 vars into dirty target page */
	CHECK(EE_Compact() == FLASH_ERROR_PROGRAM, "expected transient compact error");
	g_fail_after_programs = -1;

	/* A later transaction must recover the pending page before appending. Otherwise
	 * the write reports success on RECEIVE_DATA while reads still select PAGE0. */
	CHECK(EE_WriteVariableNoTransfer(1200U, 0xBEEFU) == NO_VALID_PAGE,
			"no-transfer write must refuse a pending page transfer");
	if (!EE_HasSpaceFor(1U)) {
		CHECK(EE_Compact() == FLASH_COMPLETE, "pending compact recovery failed");
	}
	CHECK(EE_HasSpaceFor(1U), "recovered EEPROM must have room for a new variable");
	CHECK(EE_WriteVariableNoTransfer(1200U, 0xBEEFU) == FLASH_COMPLETE,
			"write after failed compact failed");
	CHECK(EE_ReadVariable(1200U, &v) == 0U && v == 0xBEEFU,
			"write after failed compact was not readable (got 0x%04x)", v);

	/* A separate explicit compact must still work after the recovery append. */
	CHECK(EE_Compact() == FLASH_COMPLETE, "post-recovery compact failed");
	CHECK(EE_ReadVariable(1200U, &v) == 0U && v == 0xBEEFU,
			"post-recovery compact lost the new variable");

	/* Recreate a pending transfer for the original retry coverage. */
	g_fail_after_programs = 21;
	CHECK(EE_Compact() == FLASH_ERROR_PROGRAM, "expected second transient compact error");
	g_fail_after_programs = -1;
	CHECK(EE_Compact() == FLASH_COMPLETE, "in-place retry of EE_Compact after transient error failed");
	CHECK(EE_GetFreeSlots() == EE_TOTAL_SLOTS - 201U, "in-place compact retry left wrong free slot count");
	CHECK(EE_ReadVariable(1050U, &v) == 0U && v == 0xCAFEU, "data lost on in-place compact retry");
	CHECK(g_nor_violation_errors == 0U && g_oob_errors == 0U, "flash physics/OOB error");
}

static void test_torn_erase_recovery_and_data_cache(void) {
	/* A torn erase of the target page must preserve the current valid page. */
	sim_reset(8);
	CHECK(EE_Init() == FLASH_COMPLETE, "target-erase test format failed");
	for (uint16_t i = 0; i < 8U; i++) {
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + i), (uint16_t)(0x6100U + i)) == FLASH_COMPLETE,
				"target-erase seed %u failed", i);
	}
	g_flash[PAGE_SIZE + 32U] = 0U; /* Force a target-sector erase. */
	g_partial_erase_attempt = (int32_t)g_erase_attempts + 1;
	CHECK(EE_Compact() == FLASH_ERROR_OPERATION, "expected interrupted target erase");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE,
			"valid source header changed during interrupted target erase");
	CHECK(EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == 0xA55AU,
			"target erase did not leave an unrecognized header");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U,
			"data cache enable state must be restored after erase failure");
	g_partial_erase_attempt = -1;
	CHECK(EE_Init() == FLASH_COMPLETE, "recovery after interrupted target erase failed");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE &&
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == ERASED,
			"target recovery must retain the valid page and erase only the damaged page");
	for (uint16_t i = 0; i < 8U; i++) {
		uint16_t value = 0U;
		CHECK(EE_ReadVariable((uint16_t)(1000U + i), &value) == 0U && value == (uint16_t)(0x6100U + i),
				"target erase recovery lost variable %u", i);
	}

	/* Once the receiving page is complete, a torn erase of the old valid page
	 * must finish from RECEIVE_DATA without consulting the damaged source. */
	sim_reset(8);
	CHECK(EE_Init() == FLASH_COMPLETE, "old-erase test format failed");
	for (uint16_t i = 0; i < 8U; i++) {
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + i), (uint16_t)(0x6200U + i)) == FLASH_COMPLETE,
				"old-erase seed %u failed", i);
	}
	g_partial_erase_attempt = (int32_t)g_erase_attempts + 1;
	CHECK(EE_Compact() == FLASH_ERROR_OPERATION, "expected interrupted old-page erase");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == 0xA55AU &&
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == RECEIVE_DATA,
			"expected damaged old page and complete receiving page");
	g_partial_erase_attempt = -1;
	uint32_t cache_resets_before = g_data_cache_reset_calls;
	CHECK(EE_Init() == FLASH_COMPLETE, "recovery after interrupted old-page erase failed");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == ERASED &&
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == VALID_PAGE,
			"recovery must finalize the complete receiving page");
	CHECK(g_data_cache_reset_calls > cache_resets_before,
			"sector erase must invalidate the flash data cache");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCEN) != 0U,
			"data cache must be enabled after successful recovery");
	CHECK((mock_flash_regs.ACR & FLASH_ACR_DCRST) == 0U,
			"DCRST must be cleared after sector erase reset");
	for (uint16_t i = 0; i < 8U; i++) {
		uint16_t value = 0U;
		CHECK(EE_ReadVariable((uint16_t)(1000U + i), &value) == 0U && value == (uint16_t)(0x6200U + i),
				"old-page erase recovery lost variable %u", i);
	}
}

static void test_preflight_skip_unchanged_refloat_pattern(void) {
	/* Model Refloat's 80-word (160-halfword) save pattern with read-only preflight:
	 * editing 1 of 80 variables should require only 2 halfword writes (1 variable)
	 * and skip the other 79 variables before ever entering flash maintenance. */
	sim_reset(160);
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed");

	uint32_t cfg[80];
	for (int i = 0; i < 80; i++) {
		cfg[i] = 0x10000000U + (uint32_t)i;
	}
	/* Initial save: all 80 words (160 halfwords) changed */
	for (int i = 0; i < 80; i++) {
		uint16_t hi = (uint16_t)(cfg[i] >> 16);
		uint16_t lo = (uint16_t)(cfg[i] & 0xFFFFU);
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + 2 * i), hi) == FLASH_COMPLETE, "init hi");
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + 2 * i + 1), lo) == FLASH_COMPLETE, "init lo");
	}

	/* User edits 1 parameter (word 42) and re-saves all 80 words */
	cfg[42] = 0xDEADBEEFU;
	uint32_t maintenance_entries = 0U;
	uint32_t progs_before = g_program_calls;
	for (int i = 0; i < 80; i++) {
		uint16_t hi = (uint16_t)(cfg[i] >> 16);
		uint16_t lo = (uint16_t)(cfg[i] & 0xFFFFU);
		uint16_t old_hi = 0, old_lo = 0;
		bool changed = (EE_ReadVariable((uint16_t)(1000U + 2 * i), &old_hi) != 0U || old_hi != hi ||
				EE_ReadVariable((uint16_t)(1000U + 2 * i + 1), &old_lo) != 0U || old_lo != lo);
		if (!changed) {
			continue;
		}
		maintenance_entries++;
		CHECK(EE_HasSpaceFor(2U), "preflight failed");
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + 2 * i), hi) == FLASH_COMPLETE, "edit hi");
		CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + 2 * i + 1), lo) == FLASH_COMPLETE, "edit lo");
	}
	CHECK(maintenance_entries == 1U, "expected only 1 maintenance entry for 1 changed word, got %u",
			maintenance_entries);
	CHECK(g_program_calls == progs_before + 4U, "expected 4 halfword programs (2 records), got %u",
			g_program_calls - progs_before);
}

static void test_double_valid_and_unrecoverable_header_recovery(void) {
	/* Both empty pages marked VALID_PAGE must not silently pick one in EE_FindValidPage()
	 * and must recover via EE_Init() -> EE_Format(). */
	sim_reset(8);
	uint16_t both_valid = VALID_PAGE;
	memcpy(&g_flash[0], &both_valid, sizeof(both_valid));
	memcpy(&g_flash[PAGE_SIZE], &both_valid, sizeof(both_valid));
	uint16_t dummy = 0U;
	CHECK(EE_ReadVariable(1000U, &dummy) == NO_VALID_PAGE,
			"EE_ReadVariable must reject split-brain double VALID_PAGE");
	CHECK(EE_WriteVariableNoTransfer(1000U, 0x1234U) == NO_VALID_PAGE,
			"EE_WriteVariableNoTransfer must reject double VALID_PAGE");
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed to recover double VALID_PAGE");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE &&
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == ERASED,
			"double VALID_PAGE recovery did not reformat cleanly");
	CHECK(EE_WriteVariable(1000U, 0x1234U) == FLASH_COMPLETE, "write after double VALID_PAGE format failed");
	CHECK(EE_ReadVariable(1000U, &dummy) == 0U && dummy == 0x1234U, "readback after double VALID_PAGE recovery failed");

	/* Both pages marked RECEIVE_DATA is also unrecoverable and must trigger EE_Format(). */
	sim_reset(8);
	uint16_t both_rx = RECEIVE_DATA;
	memcpy(&g_flash[0], &both_rx, sizeof(both_rx));
	memcpy(&g_flash[PAGE_SIZE], &both_rx, sizeof(both_rx));
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed to recover double RECEIVE_DATA");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == VALID_PAGE &&
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == ERASED,
			"double RECEIVE_DATA recovery did not reformat cleanly");

	/* Simulate legacy EE_PageTransfer power loss right after marking NewPage
	 * VALID_PAGE and before erasing OldPage: both headers are VALID_PAGE, but
	 * PAGE1 holds compacted live data and PAGE0 holds older overwrites.
	 * EE_Init() must keep PAGE1's live values instead of formatting both! */
	sim_reset(4);
	CHECK(EE_Init() == FLASH_COMPLETE, "legacy split setup format failed");
	/* Fill PAGE0 with multiple writes to va 1000..1003, latest value 0x9000+i */
	for (uint16_t round = 0U; round < 3U; round++) {
		for (uint16_t i = 0U; i < 4U; i++) {
			CHECK(EE_WriteVariableNoTransfer((uint16_t)(1000U + i),
					(uint16_t)(0x7000U + round * 0x1000U + i)) == FLASH_COMPLETE,
					"legacy seed write failed");
		}
	}
	/* Compacted copy in PAGE1 (1 slot per var = 4 slots vs 12 slots on PAGE0) */
	for (uint16_t i = 0U; i < 4U; i++) {
		uint32_t slot_off = PAGE_SIZE + 4U + (uint32_t)i * 4U;
		uint16_t val = (uint16_t)(0x9000U + i);
		uint16_t va = (uint16_t)(1000U + i);
		memcpy(&g_flash[slot_off], &val, sizeof(val));
		memcpy(&g_flash[slot_off + 2U], &va, sizeof(va));
	}
	memcpy(&g_flash[PAGE_SIZE], &both_valid, sizeof(both_valid));
	CHECK(EE_Init() == FLASH_COMPLETE, "EE_Init failed to recover legacy dual VALID_PAGE");
	CHECK(EE_FLASH_READ16(PAGE0_BASE_ADDRESS) == ERASED &&
			EE_FLASH_READ16(PAGE1_BASE_ADDRESS) == VALID_PAGE,
			"dual VALID_PAGE recovery must keep compact PAGE1 and erase PAGE0");
	for (uint16_t i = 0U; i < 4U; i++) {
		uint16_t out = 0U;
		CHECK(EE_ReadVariable((uint16_t)(1000U + i), &out) == 0U && out == (uint16_t)(0x9000U + i),
				"dual VALID_PAGE recovery lost variable %u", i);
	}
}

int main(void) {
	test_format_and_preflight_capacity();
	test_skip_unchanged_and_no_hidden_transfer();
	test_explicit_compaction_and_bulk_reservation();
	test_legacy_write_variable_auto_transfer();
	test_power_loss_recovery_idempotent();
	test_torn_erase_recovery_and_data_cache();
	test_preflight_skip_unchanged_refloat_pattern();
	test_double_valid_and_unrecoverable_header_recovery();

	if (g_failures > 0) {
		fprintf(stderr, "FAILED: %d failure(s)\n", g_failures);
		return 1;
	}
	printf("PASS: all eeprom redesign tests passed (NOR flash physics verified)\n");
	return 0;
}
