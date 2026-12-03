/* HTFP application: sampling, the radio link and the firing sequence. */
#ifndef HTFP_APP_H
#define HTFP_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HTFP_FW_MAJOR 2u
#define HTFP_FW_MINOR 0u

/* AD7193 filter word at boot (output rate ~ 4800/FS Hz before channel
 * switching; FS 2 gives ~600 conversions/s over the two channels). */
#ifndef HTFP_AD7193_DEFAULT_FS
#define HTFP_AD7193_DEFAULT_FS 2u
#endif
/* How often the AD7193 die temperature is read while idle (ms; 0 = never).
 * Each read pauses the load-cell stream for a few ms and is never done while
 * the firing sequence runs. */
#ifndef HTFP_AD7193_TEMP_PERIOD_MS
#define HTFP_AD7193_TEMP_PERIOD_MS 5000u
#endif
/* Boot-time SiK radio check (0 skips it, e.g. for a bench cable). */
#ifndef HTFP_RADIO_CHECK
#define HTFP_RADIO_CHECK 1
#endif

void htfp_app_init(void);
void htfp_app_poll(void);
/* EXTI callback for the AD7193 DOUT/RDY line. */
void htfp_app_drdy_isr(void);

#ifdef __cplusplus
}
#endif
#endif
