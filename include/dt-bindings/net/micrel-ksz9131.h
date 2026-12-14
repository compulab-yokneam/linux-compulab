/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _DT_BINDINGS_MICREL_KSZ9131_H
#define _DT_BINDINGS_MICREL_KSZ9131_H

/* Per-LED activity and link-speed bitmap for micrel,led-modes. */
#define KSZ9131_LED_ACTIVITY	(1 << 0)
#define KSZ9131_LED_SPEED_10	(1 << 1)
#define KSZ9131_LED_SPEED_100	(1 << 2)
#define KSZ9131_LED_SPEED_1000	(1 << 3)
#define KSZ9131_LED_MASK		0xf
#define KSZ9131_LED_OFF		0
#define KSZ9131_LED_LINK		(KSZ9131_LED_SPEED_10 | \
				 KSZ9131_LED_SPEED_100 | \
				 KSZ9131_LED_SPEED_1000)
#define KSZ9131_LED_LINK_ACTIVITY (KSZ9131_LED_LINK | KSZ9131_LED_ACTIVITY)

#endif
