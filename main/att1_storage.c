#include "att1_storage.h"

#include "soc/soc_caps.h"
#include "sdkconfig.h"

#if defined(SOC_SPIRAM_SUPPORTED) && SOC_SPIRAM_SUPPORTED && \
    defined(CONFIG_SPIRAM) && CONFIG_SPIRAM
extern const att1_storage_ops_t att1_psram_storage_ops;
#endif
extern const att1_storage_ops_t att1_internal_storage_ops;

static const att1_storage_ops_t *active_ops = NULL;

bool att1_storage_init(void)
{
    active_ops = NULL;

#if defined(SOC_SPIRAM_SUPPORTED) && SOC_SPIRAM_SUPPORTED && \
    defined(CONFIG_SPIRAM) && CONFIG_SPIRAM
    /* Prefer external RAM when it is present and a safe allocation succeeds.
     * If PSRAM is absent or exhausted, fall through to the internal ring. */
    if (att1_psram_storage_ops.init &&
        att1_psram_storage_ops.init()) {
        active_ops = &att1_psram_storage_ops;
        return true;
    }
#endif

    if (att1_internal_storage_ops.init &&
        att1_internal_storage_ops.init()) {
        active_ops = &att1_internal_storage_ops;
        return true;
    }
    return false;
}

void att1_storage_enqueue(uint32_t frame_number, const uint8_t *payload,
                          uint16_t true_len, uint16_t stored_len,
                          bool body_complete, int8_t rssi, uint8_t rate,
                          uint8_t channel)
{
    if (!active_ops || !active_ops->enqueue) return;
    active_ops->enqueue(frame_number, payload, true_len, stored_len,
                        body_complete, rssi, rate, channel);
}

void att1_storage_formatter_task(void *arg)
{
    if (active_ops && active_ops->formatter_task) {
        active_ops->formatter_task(arg);
    }
}

void att1_storage_drain_task(void *arg)
{
    if (active_ops && active_ops->drain_task) {
        active_ops->drain_task(arg);
    }
}

uint32_t att1_storage_pending_bytes(void)
{
    if (!active_ops || !active_ops->pending_bytes) return 0;
    return active_ops->pending_bytes();
}

const char *att1_storage_name(void)
{
    return active_ops ? active_ops->name : "none";
}

bool att1_storage_uses_psram(void)
{
    return active_ops ? active_ops->uses_psram : false;
}

const att1_storage_ops_t *att1_storage_active(void)
{
    return active_ops;
}
