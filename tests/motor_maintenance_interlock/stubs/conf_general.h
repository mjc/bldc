#ifndef CONF_GENERAL_H_
#define CONF_GENERAL_H_

#include <stdbool.h>
#include "datatypes.h"

#define FOC_CCMRAM
#define FOC_SRAM2_DMA
#define FOC_ICODERAM
#define MCCONF_FOC_OBSERVER_TYPE FOC_OBSERVER_SATURATED_FLUX
#define MCCONF_FOC_FLUX_DROP 0.0f

extern volatile backup_data g_backup;
void conf_general_read_mc_configuration(mc_configuration *conf, bool is_motor_2);
bool conf_general_store_mc_configuration(mc_configuration *conf, bool is_motor_2);
void conf_general_read_app_configuration(app_configuration *conf);
bool conf_general_store_app_configuration(app_configuration *conf);
bool conf_general_store_backup_data(void);

#endif
