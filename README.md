# RocketSim

Motor de simulação e análise de voo de foguetes, escrito em Julia. Este repositório está sendo construído por etapas; a versão `0.1.0` implementa somente a **Etapa 1: voo vertical 1D, motor `.eng`, massa variável e validação analítica**.

> **Segurança e escopo:** projeto educacional de simulação. Não contém instruções de fabricação de motores ou propelentes. Use curvas de motores comerciais obtidas de fontes legítimas. O motor incluído é explicitamente fictício e serve apenas para testar o software.

## Comece por aqui: aplicativo no navegador

```sh
julia --project=. -e "using Pkg; Pkg.instantiate()"
julia --project=. web/server.jl
```

Abra <http://127.0.0.1:8050>, envie a carta de lançamento (`.toml`) e, se quiser, o motor (`.eng`), ou use um exemplo. O programa busca o clima do local e da data, simula e mostra telemetria animada, trajetória, verificações, o efeito do clima e, para o Falcon 1, a comparação com o voo real. O servidor só aceita conexões do próprio computador.

Ao soltar a carta, a análise começa sozinha. O local e a data ficam em `[lancamento]` (ou `[local]` nos veículos orbitais):

```toml
nome = "Natal"                  # ou latitude = -5.92 e longitude = -35.16
data_hora = "15/01/2027 09:00"  # ou "2027-01-15T09:00", "hoje 14:00", "amanha 09:00"
```

A hora é a do local. A previsão alcança 15 dias à frente; antes de 2022 há vento apenas perto do solo.

## Requisitos

- Julia 1.10 ou superior (recomendado; não validado nesta sessão)
- Dependência: DifferentialEquations.jl

## Instalação e execução

Na raiz do projeto:

```sh
julia --project=. -e 'using Pkg; Pkg.instantiate()'
julia --project=. examples/vertical_flight.jl
julia --project=. -e 'using Pkg; Pkg.test()'
```

## Entradas

- `examples/rocket.toml`: configuração ilustrativa. `dry_mass_kg` é a massa seca do foguete **sem o motor carregado**.
- `data/motors/EXEMPLO_FICTICIO.eng`: curva inventada, não representa produto comercial.
- Para dados reais, obtenha o `.eng` publicado pelo fabricante ou no ThrustCurve.org e mantenha a atribuição/origem junto ao arquivo.

O parser usa o formato RASP `.eng`: diâmetro/comprimento em mm; massas de propelente e motor carregado em kg; curva em segundos e newtons. A massa do invólucro é calculada como massa carregada menos massa de propelente.

## Física da Etapa 1

O foguete é aproximado por uma partícula que se move somente no eixo vertical. O estado é `u = [h, v]`:

- `dh/dt = v`
- `dv/dt = T(t)/m(t) - g`
- `m(t) = m_seca_foguete + m_invólucro_motor + m_propelente_restante(t)`

O foguete em repouso permanece na rampa até o empuxo superar o peso; se isso nunca acontecer, a simulação retorna um erro. O empuxo é interpolado linearmente entre os pontos do `.eng`, e o ponto inicial `(0, 0)` é inserido quando o arquivo o omite. O propelente restante é estimado pela fração do impulso acumulado da curva, assumindo vazão mássica proporcional ao empuxo (velocidade efetiva de exaustão constante). Essa aproximação é explicitada porque o `.eng` não fornece diretamente uma série temporal de massa.

A gravidade é constante (`9.80665 m/s²` por padrão). Arrasto, vento, rotação terrestre, variação de gravidade e paraquedas ainda não fazem parte desta etapa. O evento de apogeu ocorre quando a velocidade vertical cruza zero de cima para baixo; o fim da queima é conhecido pelo último tempo da curva do motor.

## Testes

Os testes integram numericamente a queda livre e o lançamento vertical sem arrasto e comparam com as soluções fechadas:

- `h(t) = h₀ + v₀t - ½gt²`
- `v(t) = v₀ - gt`
- para lançamento a partir do solo, `h_apogeu = v₀²/(2g)`.

Também verificam parser, interpolação de empuxo, consumo de propelente e término no apogeu.

## Estrutura

```text
src/       motor e dinâmica vertical
viz/       reservado para visualização (etapa 4/7)
report/    reservado para relatório (etapa 6)
data/      curvas de motor e dados de entrada
examples/  execuções demonstrativas
test/      testes automatizados
```

## Limitações conhecidas da Etapa 1

1. Modelo 1D: não calcula deslocamento horizontal nem atitude.
2. Sem arrasto e sem vento: o apogeu será superestimado em relação a um voo real.
3. Massa consumida estimada a partir do impulso acumulado; não substitui telemetria de massa/vazão do fabricante.
4. A curva `.eng` é tratada como a curva de empuxo de referência, sem dispersão do motor.
5. O exemplo de motor e os valores do exemplo são fictícios.

## Roadmap

1. Voo vertical e testes analíticos (implementado nesta entrega).
2. Arrasto, atmosfera e paraquedas.
3. Clima NASA POWER, vento e dinâmica 3D.
4. Métricas e gráficos CairoMakie.
5. Monte Carlo e sensibilidade.
6. Relatório Quarto/Typst.
7. Animação GLMakie.

A arquitetura será estendida posteriormente para a simulação multiestágio do Saturn V, sem implementar essa missão nesta fase.


## Interface e gráficos — atualização visual da Etapa 1

O RocketSim agora inclui duas camadas de visualização, ambas em Julia:
- **GLMakie:** dashboard desktop para acompanhar os resultados da simulação.
- **CairoMakie:** exportação de gráficos científicos em PNG.

### Instalar dependências
Na raiz do projeto, execute `julia --project=. -e "using Pkg; Pkg.instantiate()"`. A primeira instalação do GLMakie pode demorar por causa da compilação das dependências gráficas.

### Abrir a interface desktop
Execute `julia --project=. examples/dashboard.jl`. O dashboard apresenta apogeu, tempo até apogeu, velocidade máxima, massa inicial, altitude × tempo, velocidade × tempo, empuxo × tempo e uma representação 3D da trajetória vertical.

**Limitação explícita da Etapa 1:** a trajetória ainda é unidimensional. O painel 3D representa o eixo vertical Z; não significa que vento ou movimento lateral já estejam simulados. Esses recursos entram na Etapa 3.

### Exportar gráficos científicos
Execute `julia --project=. examples/export_plots.jl`. Os PNGs são salvos em `results/plots/`: `altitude_tempo.png`, `velocidade_tempo.png`, `aceleracao_tempo.png` e `forcas_tempo.png`.

A interface não altera o motor numérico. A Etapa 1 continua sendo um modelo de ponto de massa vertical, com empuxo interpolado da curva `.eng`, massa variável, gravidade constante e sem arrasto/vento. O motor `EXEMPLO_FICTICIO.eng` é fictício e serve apenas para demonstração e testes.

## Interface interativa

```sh
julia --project=. examples/app.jl
```

Em **Ar e tempo**, escolha voo sem ar, atmosfera padrão ou a previsão do [Open-Meteo](https://open-meteo.com) para uma latitude e longitude (precisa de internet; uso gratuito apenas não comercial; dados sob CC BY 4.0). Com ar, a simulação calcula arrasto (Cd constante) e deriva pelo vento, como ponto de massa em 3D.

Permite escolher o motor, a gravidade (Terra, Marte ou Lua), a massa seca, a altitude e a velocidade iniciais, com resultados e gráficos atualizados na hora. É possível fixar um voo como referência para comparar e salvar os gráficos (PNG) ou os dados (CSV) em `results/`. Para usar outros motores, coloque os arquivos `.eng` em `data/motors/` e abra a interface novamente. O programa continua rodando até a janela ser fechada.

## Análise de voo a partir de uma ficha de lançamento

Descreva o foguete em uma ficha TOML (copie `data/cards/exemplo.toml`) e rode:

```sh
julia --project=. examples/analyze.jl data/cards/exemplo.toml
julia --project=. examples/analyze.jl data/cards/exemplo.toml --locais --horas=24
julia --project=. examples/analyze.jl data/cards/exemplo.toml --vento=4   # sem internet
```

Gera em `results/analise/` o relatório, a telemetria (CSV) e um GIF animado. `--locais` compara locais candidatos com a previsão do Open-Meteo (precisa de internet) e não substitui autorização de lançamento. Modelos, referências e limitações: [docs/MODELOS.md](docs/MODELOS.md).

## Voo orbital (Falcon 1, dados reais)

```sh
julia --project=. examples/orbital.jl
```

Simula os dois estágios do Falcon 1 (voo 4) até a órbita, compara os eventos com o voo real e gera relatório, CSV e GIF em `results/orbital/`. Para outro foguete de dois estágios, copie `data/veiculos/falcon1_voo4.toml` e troque os dados. Veja [docs/MODELOS.md](docs/MODELOS.md).
