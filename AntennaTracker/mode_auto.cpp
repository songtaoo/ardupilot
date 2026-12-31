#include "mode.h"

#include "Tracker.h"

void ModeAuto::update()
{
#if AP_AEROGUARD_RX_ENABLED
    if (tracker.g.ag_auto != 0) {
        if (tracker.aeroguard_pointing()) {
            tracker.nav_status.bearing = wrap_360(tracker.nav_status.bearing);
            update_auto();
        } else {
            // Hold position outputs, stop rate-driven axes. Never fall back to scan.
            if (tracker.g.servo_yaw_type != SERVO_TYPE_POSITION) {
                SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 0);
            }
            if (tracker.g.servo_pitch_type != SERVO_TYPE_POSITION) {
                SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 0);
            }
        }
        return;
    }
#endif
    if (tracker.vehicle.location_valid) {
        update_auto();
    } else if (tracker.target_set || (tracker.g.auto_opts.get() & (1 << 0)) != 0) {
        update_scan();
    }
}
