"""
    MotorCurve

Parsed RASP/ThrustCurve `.eng` motor data. SI units: diameter and length in m,
thrust in N, time in s, and masses in kg. `loaded_mass_kg` and
`propellant_mass_kg` come from the motor header.
"""
struct MotorCurve
    designation::String
    diameter_m::Float64
    length_m::Float64
    delays::String
    propellant_mass_kg::Float64
    loaded_mass_kg::Float64
    times_s::Vector{Float64}
    thrust_N::Vector{Float64}
    cumulative_impulse_Ns::Vector{Float64}
    burn_time_s::Float64
end

"""Parse a RASP `.eng` file. Header masses are conventionally in grams and
geometry in millimetres; curve columns are time (s) and thrust (N).
The parser accepts comments/blank lines and rejects malformed or nonphysical data.
RASP curves may omit the initial point: when the first time is positive, `(0, 0)`
is inserted so that the first ramp counts towards thrust and total impulse."""
function load_eng(path::AbstractString)::MotorCurve
    lines = readlines(path)
    header = nothing
    points = Tuple{Float64,Float64}[]
    for raw in lines
        line = strip(first(split(raw, ';'; limit=2)))
        isempty(line) && continue
        startswith(line, "#") && continue
        fields = split(line)
        if header === nothing
            header = fields
            length(fields) >= 6 || error("Cabeçalho .eng inválido: esperados 6 campos.")
            continue
        end
        length(fields) >= 2 || error("Linha de curva .eng inválida: $raw")
        push!(points, (parse(Float64, fields[1]), parse(Float64, fields[2])))
    end
    header === nothing && error("Arquivo .eng vazio: $path")
    length(points) >= 2 || error("A curva do motor precisa de pelo menos 2 pontos.")
    first(points)[1] >= 0 || error("Tempos do .eng não podem ser negativos.")
    first(points)[1] > 0 && pushfirst!(points, (0.0, 0.0))
    times = first.(points)
    thrust = last.(points)
    all(diff(times) .> 0) || error("Os tempos do .eng devem ser estritamente crescentes.")
    all(thrust .>= 0) || error("Empuxo não pode ser negativo.")
    diameter = parse(Float64, header[2]) / 1000
    length_m = parse(Float64, header[3]) / 1000
    propellant = parse(Float64, header[5]) / 1000
    loaded = parse(Float64, header[6]) / 1000
    0 < propellant <= loaded || error("Massas do motor .eng inconsistentes.")
    diameter > 0 && length_m > 0 || error("Geometria do motor deve ser positiva.")
    impulse = zeros(length(times))
    for i in 2:length(times)
        impulse[i] = impulse[i-1] + (thrust[i-1] + thrust[i]) * (times[i] - times[i-1]) / 2
    end
    impulse[end] > 0 || error("Impulso total da curva deve ser positivo.")
    return MotorCurve(join(header[1:1]), diameter, length_m, header[4], propellant,
                      loaded, times, thrust, impulse, times[end])
end

"""Linearly interpolate motor thrust. Input/output units: s and N."""
function thrust_at(motor::MotorCurve, t_s::Real)::Float64
    (t_s < motor.times_s[1] || t_s > motor.burn_time_s) && return 0.0
    i = searchsortedlast(motor.times_s, Float64(t_s))
    i >= length(motor.times_s) && return motor.thrust_N[end]
    i = max(i, 1)
    t0, t1 = motor.times_s[i], motor.times_s[i+1]
    f = (Float64(t_s) - t0) / (t1 - t0)
    return muladd(f, motor.thrust_N[i+1] - motor.thrust_N[i], motor.thrust_N[i])
end

"""Estimate remaining propellant from cumulative thrust impulse fraction.
Input/output units: s and kg. This assumes propellant mass flow is proportional
to instantaneous thrust (constant effective exhaust velocity approximation)."""
function remaining_propellant(motor::MotorCurve, t_s::Real)::Float64
    t = Float64(t_s)
    t <= motor.times_s[1] && return motor.propellant_mass_kg
    t >= motor.burn_time_s && return 0.0
    i = searchsortedlast(motor.times_s, t)
    i = max(i, 1)
    dt = t - motor.times_s[i]
    partial = motor.cumulative_impulse_Ns[i] +
              (motor.thrust_N[i] + thrust_at(motor, t)) * dt / 2
    fraction = clamp(partial / motor.cumulative_impulse_Ns[end], 0.0, 1.0)
    return motor.propellant_mass_kg * (1 - fraction)
end
