# Modelos e referências

| O que é calculado | Modelo | Referência |
|---|---|---|
| Centro de pressão e margem estática | Método de Barrowman, aletas trapezoidais, pequeno ângulo de ataque | J. S. Barrowman, *The Practical Calculation of the Aerodynamic Characteristics of Slender Finned Vehicles*, 1967 |
| Arrasto (atrito, forma, base) | Composição por componentes, atrito turbulento | S. Niskanen, *OpenRocket Technical Documentation*, 2009; S. F. Hoerner, *Fluid-Dynamic Drag*, 1965 |
| Atmosfera sem previsão | Atmosfera padrão | *U.S. Standard Atmosphere*, 1976 |
| Viscosidade, Mach, temperatura de recuperação | Sutherland; escoamento compressível | J. D. Anderson, *Fundamentals of Aerodynamics* |
| Aquecimento da parede | Placa plana turbulenta, Nu = 0,0296·Re^0,8·Pr^(1/3); parede fina concentrada | Incropera e DeWitt, *Fundamentals of Heat and Mass Transfer* |
| Empuxo, impulso total, Isp | Curva do motor (.eng) | G. P. Sutton e O. Biblarz, *Rocket Propulsion Elements* |
| Flutter das aletas | Critério aproximado | D. J. Martin, NACA TN 4197, 1958 |
| Descida | Arrasto de paraquedas | T. W. Knacke, *Parachute Recovery Systems Design Manual*, 1992 |
| Limites de vento e empuxo/peso | Código de segurança | [NAR High Power Rocket Safety Code](https://www.nar.org/?p=74) |

## Limitações
- É uma previsão de base, **não validada contra voo real**.
- Ponto de massa: sem rotação; o foguete se alinha instantaneamente ao vento relativo.
- Sem arrasto de onda: não use acima de Mach 0,9.
- Paraquedas abre instantaneamente no apogeu; não há cargas de abertura.
- A pressão na câmara do motor não é calculada: o `.eng` não traz bocal nem grão.
- Propriedades dos materiais e coordenadas dos locais são valores típicos/aproximados.
- O aquecimento é de um ponto (fim do nariz), sem radiação nem condução.
