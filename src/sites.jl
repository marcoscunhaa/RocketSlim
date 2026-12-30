# Candidate launch locations. Coordinates are approximate and only used for the weather.
struct LaunchSite
    name::String
    latitude::Float64
    longitude::Float64
end

const LAUNCH_SITES = [
    LaunchSite("Barreira do Inferno (RN)", -5.92, -35.16),
    LaunchSite("Alcântara (MA)", -2.37, -44.40),
    LaunchSite("Spaceport America (EUA)", 32.99, -106.97),
    LaunchSite("Black Rock Desert (EUA)", 40.85, -119.12),
    LaunchSite("Mojave (EUA)", 35.35, -117.81),
    LaunchSite("Esrange (Suécia)", 67.89, 21.10),
]

"""
    rank_sites(card; sites, hours_ahead=0, fetcher=fetch_openmeteo)

Fly the card with each site's forecast and sort: sites passing every check first,
then by landing distance. Sites whose forecast fails are reported, not hidden.
"""
function rank_sites(card::LaunchCard; sites=LAUNCH_SITES, hours_ahead::Integer=0, fetcher=fetch_openmeteo)
    ranked, failed = [], Tuple{LaunchSite,String}[]
    for site in sites
        try
            atmosphere = fetcher(site.latitude, site.longitude; hours_ahead)
            mission = fly_mission(card; atmosphere, dt=0.05)
            push!(ranked, (; site, mission, passed=count(x -> x[2], mission.checks)))
        catch err
            err isa InterruptException && rethrow()
            push!(failed, (site, sprint(showerror, err)))
        end
    end
    sort!(ranked; by=x -> (-x.passed, x.mission.summary.landing_distance_m))
    return ranked, failed
end
