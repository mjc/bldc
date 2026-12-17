#ifndef TEST_STUB_MEMPOOLS_H_
#define TEST_STUB_MEMPOOLS_H_

#include "datatypes.h"

mc_configuration *mempools_alloc_mcconf(void);
void mempools_free_mcconf(mc_configuration *conf);

#endif
