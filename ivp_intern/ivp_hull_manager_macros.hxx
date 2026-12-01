// Copyright (C) Ipion Software GmbH 1999-2000. All rights reserved.

#include <cstring>

bool IVP_Hull_Manager::is_finite_hull_value(IVP_FLOAT value)
{
    // Floating-point comparisons may treat NaN as ordered under fast math.
    unsigned int bits;
    std::memcpy(&bits, &value, sizeof(bits));
    return (bits & 0x7f800000u) != 0x7f800000u;
}

bool IVP_Hull_Manager::get_expired_synapse_time(IVP_FLOAT &syn_val)
{
    if ( !sorted_synapses.has_valid_min_elem() ) return false;

    const IVP_FLOAT min_value = sorted_synapses.find_min_value();
    if ( !is_finite_hull_value(min_value) || !is_finite_hull_value(hull_value_next_psi) ) return false;

    syn_val = min_value - hull_value_next_psi;
    return is_finite_hull_value(syn_val) && syn_val < 0.0f;
}

IVP_BOOL IVP_Hull_Manager::are_events_in_hull()
{
    IVP_FLOAT syn_val;
    return get_expired_synapse_time(syn_val) ? IVP_TRUE : IVP_FALSE;
}

void IVP_Hull_Manager::check_hull_synapses()
{
    IVP_FLOAT syn_val;
    int maxcnt = 100;
    while ( get_expired_synapse_time(syn_val) ) {
        // A callback may remove the last entry, so check the head each time.
        IVP_Listener_Hull *syn = (IVP_Listener_Hull *)sorted_synapses.find_min_elem();
        syn->hull_limit_exceeded_event(this,syn_val); // syn must update or remove itself
        if (maxcnt-- <0) break;
    }
}

void IVP_Hull_Manager::increase_hull_by_x(IVP_Time t_now, IVP_FLOAT delta_time, IVP_FLOAT gradient_, IVP_FLOAT center_gradient_)
{
    const IVP_FLOAT dt = t_now - last_vpsi_time;
    const IVP_FLOAT next_gradient = gradient_ * IVP_HULL_MANAGER_GRADIENT_FACTOR;
    const IVP_FLOAT next_hull_value = hull_value_last_vpsi + gradient * dt;
    const IVP_FLOAT next_center_value = hull_center_value_last_vpsi + center_gradient * dt;
    const IVP_FLOAT next_psi_value = next_hull_value + delta_time * next_gradient;

    // Keep the last valid hull state if the solver reports an invalid speed.
    if ( !is_finite_hull_value(next_gradient) || !is_finite_hull_value(center_gradient_) ||
         !is_finite_hull_value(next_hull_value) || !is_finite_hull_value(next_center_value) ||
         !is_finite_hull_value(next_psi_value) ) return;

    hull_value_last_vpsi = next_hull_value;
    hull_center_value_last_vpsi = next_center_value;
    last_vpsi_time = t_now;
    gradient = next_gradient;
    center_gradient = center_gradient_;
    hull_value_next_psi = next_psi_value;
    IVP_ASSERT(hull_value_next_psi >= 0.0f);
}
