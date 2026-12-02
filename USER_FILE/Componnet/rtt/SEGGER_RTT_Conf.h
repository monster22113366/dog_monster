/*********************************************************************
*                   (c) SEGGER Microcontroller GmbH                  *
*                        The Embedded Experts                        *
*                           www.segger.com                           *
**********************************************************************
*                                                                    *
*        SEGGER RTT * Real Time Transfer for embedded targets        *
*                  https://github.com/SEGGERMicro/RTT                *
*                                                                    *
**********************************************************************

---------------------------END-OF-HEADER------------------------------
Purpose : User configuration file for RTT.
          For available configuration,
          refer to SEGGER_RTT_ConfDefaults.h.

----------------------------------------------------------------------
*/

#ifndef SEGGER_RTT_CONF_H
#define SEGGER_RTT_CONF_H


/*********************************************************************
*
*       Defines, configurable
*
**********************************************************************
*/

/* Project settings for https://github.com/SEGGERMicro/RTT/tree/V8.58.0
 * Upstream commit 4d8feab3150f86f37a9d323ddc88d6cdf5673072, see LICENSE.md. */
#define SEGGER_RTT_MAX_NUM_UP_BUFFERS   (1)
#define SEGGER_RTT_MAX_NUM_DOWN_BUFFERS (1)
#define BUFFER_SIZE_UP                  (16384)
#define SEGGER_RTT_MODE_DEFAULT         SEGGER_RTT_MODE_NO_BLOCK_SKIP

#endif
/*************************** End of file ****************************/
