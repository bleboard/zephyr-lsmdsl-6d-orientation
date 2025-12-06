#ifndef LSM6DSL_PLATFORM_H
#define LSM6DSL_PLATFORM_H

#include "lsm6dsl_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

int32_t platform_write(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len);
int32_t platform_read(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len);
void platform_delay(uint32_t ms);
int platform_init(stmdev_ctx_t *dev_ctx);

#ifdef __cplusplus
}
#endif

#endif /* LSM6DSL_PLATFORM_H */