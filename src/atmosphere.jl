using Downloads: Downloads
using JSON: JSON

"""
    Atmosphere

Vertical profile sampled at `altitude_m` (above mean sea level, increasing).
Wind components point towards where the air moves: `wind_east_m_s`, `wind_north_m_s`.
"""
struct Atmosphere
    altitude_m::Vector{Float64}
    temperature_K::Vector{Float64}
    pressure_Pa::Vector{Float64}
    wind_east_m_s::Vector{Float64}
    wind_north_m_s::Vector{Float64}
    site_elevation_m::Float64
    label::String
end

const R_AIR = 287.05287  # J/(kg·K), dry air

"""ISA troposphere and lower stratosphere, without wind."""
function standard_atmosphere(site_elevation_m::Real=0.0)
    h = collect(0.0:250.0:20_000.0)
    T = [z <= 11_000 ? 288.15 - 0.0065z : 216.65 for z in h]
    p = [z <= 11_000 ? 101_325 * ((288.15 - 0.0065z) / 288.15)^5.25588 :
         22_632.1 * exp(-9.80665 * (z - 11_000) / (R_AIR * 216.65)) for z in h]
    return Atmosphere(h, T, p, zero(h), zero(h), Float64(site_elevation_m), "atmosfera padrão")
end

# Linear interpolation, holding the end values outside the profile.
function interpolate(x::Vector{Float64}, y::Vector{Float64}, q::Real)
    q <= x[1] && return y[1]
    q >= x[end] && return y[end]
    i = searchsortedlast(x, q)
    return y[i] + (q - x[i]) / (x[i+1] - x[i]) * (y[i+1] - y[i])
end

"""Temperature (K), pressure (Pa), density (kg/m³) and wind (m/s) at an altitude above sea level."""
function air_at(a::Atmosphere, altitude_m::Real)
    T = interpolate(a.altitude_m, a.temperature_K, altitude_m)
    p = exp(interpolate(a.altitude_m, log.(a.pressure_Pa), altitude_m))
    return (temperature_K=T, pressure_Pa=p, density_kg_m3=p / (R_AIR * T),
            wind_east_m_s=interpolate(a.altitude_m, a.wind_east_m_s, altitude_m),
            wind_north_m_s=interpolate(a.altitude_m, a.wind_north_m_s, altitude_m))
end

# Meteorological direction is where the wind comes FROM, clockwise from north.
wind_components(speed, from_deg) = (-speed * sind(from_deg), -speed * cosd(from_deg))

const PRESSURE_LEVELS_HPA = (1000, 975, 950, 925, 900, 850, 800, 700, 600, 500)

"""Open-Meteo forecast URL for `hours_ahead` hours from now (0 = current hour)."""
function openmeteo_url(latitude::Real, longitude::Real; hours_ahead::Integer=0)
    -90 <= latitude <= 90 || throw(ArgumentError("Latitude deve estar entre -90 e 90"))
    -180 <= longitude <= 180 || throw(ArgumentError("Longitude deve estar entre -180 e 180"))
    vars = ["temperature_2m", "surface_pressure", "wind_speed_10m", "wind_direction_10m"]
    for level in PRESSURE_LEVELS_HPA,
        v in ("temperature", "wind_speed", "wind_direction", "geopotential_height")
        push!(vars, "$(v)_$(level)hPa")
    end
    return "https://api.open-meteo.com/v1/forecast?latitude=$latitude&longitude=$longitude" *
           "&hourly=$(join(vars, ','))&wind_speed_unit=ms&timezone=auto&forecast_hours=$(hours_ahead + 1)"
end

"""Build an `Atmosphere` from an Open-Meteo JSON response, using its last hour."""
function parse_openmeteo(json::AbstractString)
    d = JSON.parse(json)
    haskey(d, "hourly") || throw(ArgumentError("Resposta do Open-Meteo sem dados: $(get(d, "reason", "motivo não informado"))"))
    hourly, elevation = d["hourly"], Float64(d["elevation"])
    at(name) = (s = get(hourly, name, nothing); s === nothing || isempty(s) || last(s) === nothing ? nothing : Float64(last(s)))

    surface = at.(("temperature_2m", "surface_pressure", "wind_speed_10m", "wind_direction_10m"))
    any(isnothing, surface) && throw(ArgumentError("Open-Meteo não retornou os dados de superfície"))
    T, p, speed, dir = surface
    u, v = wind_components(speed, dir)
    rows = [(elevation + 10, T + 273.15, 100p, u, v)]
    for level in PRESSURE_LEVELS_HPA
        z, T, speed, dir = at.(("geopotential_height_$(level)hPa", "temperature_$(level)hPa",
                                "wind_speed_$(level)hPa", "wind_direction_$(level)hPa"))
        # Levels below the ground are extrapolations of the weather model: skip them.
        (any(isnothing, (z, T, speed, dir)) || z <= elevation + 20) && continue
        u, v = wind_components(speed, dir)
        push!(rows, (z, T + 273.15, 100.0level, u, v))
    end
    length(rows) >= 2 || throw(ArgumentError("Open-Meteo não retornou o perfil em altitude"))
    sort!(rows; by=first)
    return Atmosphere((getindex.(rows, i) for i in 1:5)..., elevation,
                      "Open-Meteo $(last(hourly["time"]))")
end

"""Download the forecast for a location. Needs internet access."""
function fetch_openmeteo(latitude::Real, longitude::Real; hours_ahead::Integer=0, timeout::Real=20)
    buffer = IOBuffer()
    Downloads.download(openmeteo_url(latitude, longitude; hours_ahead), buffer; timeout)
    return parse_openmeteo(String(take!(buffer)))
end
