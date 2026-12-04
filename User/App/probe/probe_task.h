/* ============================================================================
 * probe_task.h - temporary bench probe: are the 3 arm motors there?
 *
 *   2 x Unitree IM6014 (RS485, USART3 / USART2, ids 1 / 2)
 *   1 x LingZu RS-05  (CAN2, id 5)
 *
 * Only existence is checked: frames are sent with STATUS = LOCK / zero torque,
 * no enable, no motion. All results are printed as text on UART7.
 *
 * Enabled only when ROBOT_PROBE_ONLY == 1 (robot_def.h).
 * ========================================================================== */

#ifndef PROBE_TASK_H
#define PROBE_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/* Register callbacks + init CAN2. Called from Robot_Init() before the RTOS. */
void Probe_Init(void);

/* One tick: poll the buses and print the result line. Called from the task. */
void Probe_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* PROBE_TASK_H */
