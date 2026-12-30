# Aerodynamics, heating and flutter. References in docs/MODELOS.md.

const NOSE_CP_FRACTION = Dict("conico" => 2/3, "ogiva" => 0.466, "parabolico" => 0.5, "eliptico" => 1/3)

speed_of_sound(T_K) = sqrt(1.4 * R_AIR * T_K)
viscosity(T_K) = 1.458e-6 * T_K^1.5 / (T_K + 110.4)  # Sutherland

"""Barrowman (1967): centre of pressure from the nose tip and static margin in calibres."""
function stability(c::LaunchCard)
    d, s, cr, ct, N = c.body_diameter_m, c.fin_span_m, c.fin_root_m, c.fin_tip_m, c.fin_count
    mid_chord = hypot(s, c.fin_sweep_m + ct/2 - cr/2)
    cn_nose = 2.0
    cn_fins = (1 + (d/2) / (s + d/2)) * 4N * (s/d)^2 / (1 + sqrt(1 + (2mid_chord / (cr + ct))^2))
    x_nose = NOSE_CP_FRACTION[c.nose_shape] * c.nose_length_m
    x_fins = c.fin_position_m + c.fin_sweep_m * (cr + 2ct) / (3(cr + ct)) + (cr + ct - cr*ct/(cr + ct)) / 6
    cp = (cn_nose * x_nose + cn_fins * x_fins) / (cn_nose + cn_fins)
    return (cp_m=cp, cn_alpha=cn_nose + cn_fins, margin_cal=(cp - c.cg_m) / d)
end

"""
Zero-lift drag coefficient (reference: body cross-section), after the build-up in
Niskanen (2009): turbulent skin friction, body and fin form factors and base drag.
Nose wave drag is not modelled, so it is only meaningful below about Mach 0.9.
"""
function drag_coefficient_at(c::LaunchCard, airspeed, air)
    d, L = c.body_diameter_m, c.nose_length_m + c.body_length_m
    M = airspeed / speed_of_sound(air.temperature_K)
    Re = max(air.density_kg_m3 * airspeed * L / viscosity(air.temperature_K), 1e4)
    cf = (1.50 * log(Re) - 5.6)^-2 * (M < 1 ? 1 - 0.1M^2 : (1 + 0.15M^2)^-0.58)
    area = π * d^2 / 4
    body_wet = π * d * (c.body_length_m + 0.7 * c.nose_length_m)  # nose ≈ 70 % of a cylinder
    fins_wet = 2 * c.fin_count * c.fin_span_m * (c.fin_root_m + c.fin_tip_m) / 2
    mean_chord = (c.fin_root_m + c.fin_tip_m) / 2
    friction = cf * ((1 + d / (2L)) * body_wet + (1 + 2c.fin_thickness_m / mean_chord) * fins_wet) / area
    base = M < 1 ? 0.12 + 0.13M^2 : 0.25 / M
    return friction + base
end

"""Fin flutter speed, NACA TN 4197 (Martin, 1958) in its usual model-rocket form."""
function flutter_speed(c::LaunchCard, air)
    s, cr, ct = c.fin_span_m, c.fin_root_m, c.fin_tip_m
    AR = s^2 / (s * (cr + ct) / 2)
    λ = ct / cr
    G = MATERIALS[c.fin_material].shear_Pa
    denominator = 1.337 * AR^3 * air.pressure_Pa * (λ + 1) / (2 * (AR + 2) * (c.fin_thickness_m / cr)^3)
    return speed_of_sound(air.temperature_K) * sqrt(G / denominator)
end

"""Adiabatic wall (recovery) temperature, turbulent boundary layer, r = Pr^(1/3)."""
recovery_temperature(T_K, mach) = T_K * (1 + 0.71^(1/3) * 0.2 * mach^2)

"""Turbulent flat-plate convection coefficient at distance `x` from the tip, W/(m²·K)."""
function convection_coefficient(airspeed, air, x)
    μ = viscosity(air.temperature_K)
    Re = air.density_kg_m3 * airspeed * x / μ
    k = μ * 1005 / 0.71
    return 0.0296 * Re^0.8 * 0.71^(1/3) * k / x
end
