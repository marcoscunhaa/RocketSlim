# Launch card: the TOML file in which the user describes rocket and launch.

# Typical handbook values; override them in the card when you have the data sheet.
const MATERIALS = Dict(
    "fibra_de_vidro" => (density=1850.0, heat_J_kgK=1100.0, shear_Pa=3.0e9, max_temp_C=130.0),
    "aluminio_6061"  => (density=2700.0, heat_J_kgK=896.0,  shear_Pa=26.0e9, max_temp_C=150.0),
    "compensado"     => (density=680.0,  heat_J_kgK=1300.0, shear_Pa=0.6e9, max_temp_C=90.0),
    "papelao"        => (density=700.0,  heat_J_kgK=1400.0, shear_Pa=0.2e9, max_temp_C=90.0),
    "pla"            => (density=1240.0, heat_J_kgK=1800.0, shear_Pa=1.3e9, max_temp_C=55.0),
)

struct LaunchCard
    name::String
    motor::MotorCurve
    dry_mass_kg::Float64          # without the motor
    cg_m::Float64                 # loaded rocket, measured from the nose tip
    nose_shape::String
    nose_length_m::Float64
    body_diameter_m::Float64
    body_length_m::Float64        # without the nose
    wall_thickness_m::Float64
    body_material::String
    fin_count::Int
    fin_root_m::Float64
    fin_tip_m::Float64
    fin_span_m::Float64
    fin_sweep_m::Float64          # leading edge, axial distance root to tip
    fin_position_m::Float64       # root leading edge, from the nose tip
    fin_thickness_m::Float64
    fin_material::String
    chute_diameter_m::Float64
    chute_cd::Float64
    rail_length_m::Float64
    latitude::Union{Nothing,Float64}
    longitude::Union{Nothing,Float64}
end

"""Read and validate a launch card. Motor paths are relative to the card or to `motors_dir`."""
function load_card(path::AbstractString; motors_dir=joinpath(dirname(path), "..", "motors"))
    d = TOML.parsefile(path)
    section(s) = get(d, s) do
        throw(ArgumentError("Ficha sem a seção [$s]"))
    end
    value(s, k) = get(section(s), k) do
        throw(ArgumentError("Ficha sem o campo $k em [$s]"))
    end
    function positive(s, k)
        v = value(s, k)
        v isa Real && v > 0 || throw(ArgumentError("[$s] $k deve ser um número positivo"))
        return Float64(v)
    end
    function material(s)
        m = value(s, "material")
        haskey(MATERIALS, m) || throw(ArgumentError("Material desconhecido '$m'. Opções: $(join(sort!(collect(keys(MATERIALS))), ", "))"))
        return m
    end
    file = value("foguete", "motor")
    motor_path = isfile(joinpath(dirname(path), file)) ? joinpath(dirname(path), file) : joinpath(motors_dir, file)
    isfile(motor_path) || throw(ArgumentError("Motor não encontrado: $file"))

    shape = value("nariz", "formato")
    shape in ("conico", "ogiva", "parabolico", "eliptico") ||
        throw(ArgumentError("Formato de nariz deve ser conico, ogiva, parabolico ou eliptico"))
    count = value("aletas", "quantidade")
    count in (3, 4) || throw(ArgumentError("Barrowman aqui vale para 3 ou 4 aletas"))
    site = get(d, "lancamento", Dict())
    lat, lon = get(site, "latitude", nothing), get(site, "longitude", nothing)

    card = LaunchCard(value("foguete", "nome"), load_eng(motor_path),
        positive("foguete", "massa_seca_kg"), positive("foguete", "cg_m"),
        shape, positive("nariz", "comprimento_m"),
        positive("corpo", "diametro_m"), positive("corpo", "comprimento_m"),
        positive("corpo", "espessura_m"), material("corpo"),
        count, positive("aletas", "corda_raiz_m"), Float64(value("aletas", "corda_ponta_m")),
        positive("aletas", "envergadura_m"), Float64(value("aletas", "enflechamento_m")),
        positive("aletas", "posicao_m"), positive("aletas", "espessura_m"), material("aletas"),
        positive("paraquedas", "diametro_m"), positive("paraquedas", "cd"),
        positive("lancamento", "trilho_m"), lat, lon)
    total = card.nose_length_m + card.body_length_m
    card.cg_m < total || throw(ArgumentError("O CG está fora do foguete"))
    card.fin_position_m + card.fin_root_m <= total + 1e-9 || throw(ArgumentError("As aletas passam da base do foguete"))
    card.fin_tip_m >= 0 || throw(ArgumentError("corda_ponta_m não pode ser negativa"))
    return card
end
