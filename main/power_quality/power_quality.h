/**
 * Power quality module — monitoring tasks for phase loss, voltage sag,
 * neutral current, phase sequence, energy direction, overcurrent.
 */
#ifndef POWER_QUALITY_H
#define POWER_QUALITY_H

void power_quality_monitoring_task(void *arg);
void energy_direction_task(void *arg);
void phase_monitoring_task(void *arg);
void overcurrent_monitoring_task(void *arg);

#endif /* POWER_QUALITY_H */
