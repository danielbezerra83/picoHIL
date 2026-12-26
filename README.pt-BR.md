# picoHIL

**Simulação embarcada de circuitos elétricos com interação Hardware-in-the-Loop (HIL)**

[![Licença: GPL-3.0](https://img.shields.io/badge/licen%C3%A7a-GPL--3.0-blue.svg)](LICENSE)
![Linguagem C](https://img.shields.io/badge/linguagem-C-informational)
![Plataforma testada](https://img.shields.io/badge/testado-Raspberry%20Pi%20Pico%202-success)

O **picoHIL** é um projeto experimental que executa modelos de circuitos elétricos em um microcontrolador e permite que esses modelos interajam com sinais do mundo físico. Seu núcleo, chamado **picoSPICE**, utiliza análise nodal e solucionadores de sistemas lineares para calcular grandezas elétricas. Entradas ADC recebem excitações externas, enquanto saídas PWM filtradas permitem observar tensões ou correntes calculadas.

O objetivo é explorar uma plataforma acessível para **ensino, experimentação e pesquisa em simulação embarcada e Hardware-in-the-Loop**. A execução é descrita como **quase em tempo real**: seu desempenho depende da quantidade de nós e elementos do circuito. Não há, nesta documentação, garantia de prazo de execução determinístico.

> **Estado do projeto:** experimental. Os testes informados no projeto original foram realizados na **Raspberry Pi Pico 2**. A compatibilidade com outras placas não deve ser presumida.

**Idiomas:** [English](README.md) | **Português (Brasil)**

## Sumário

1. [Visão geral e arquitetura](#visão-geral-e-arquitetura)
2. [Funcionalidades](#funcionalidades)
3. [Hardware e conexões](#hardware-e-conexões)
4. [Como começar](#como-começar)
5. [Motor de simulação picoSPICE](#motor-de-simulação-picospice)
6. [Exemplos experimentais](#exemplos-experimentais)
7. [Desempenho e limitações](#desempenho-e-limitações)
8. [Organização do repositório](#organização-do-repositório)
9. [Roadmap](#roadmap)
10. [Contribuições, licença e contato](#contribuições-licença-e-contato)

## Visão geral e arquitetura

A proposta é executar um circuito *virtual* dentro do microcontrolador, mantendo interfaces físicas para injetar sinais e observar resultados.

**Figura 1 — Visão conceitual do picoHIL**

```mermaid
flowchart LR
    EXT[Fontes e sinais externos] --> ADC[Entradas ADC]
    GPIO[Entradas digitais] --> SW[Controle de interruptores]
    ADC --> SIM
    SW --> SIM
    subgraph MCU[Microcontrolador — Raspberry Pi Pico 2]
      SIM[picoSPICE<br/>Análise nodal e solvers]
      SIM --> PWM[Saídas PWM]
    end
    PWM --> RC[Filtros RC e buffers]
    RC --> OBS[Osciloscópio / sistema externo]
```

*Diagrama conceitual, não um esquema elétrico nem uma representação exata da implementação de firmware.*

O fluxo geral envolve a leitura das entradas, a atualização das excitações do circuito simulado, a solução do sistema de equações e a disponibilização das grandezas calculadas nas saídas. Os detalhes de agendamento e temporização devem ser verificados no código-fonte.

## Funcionalidades

- **Solvers lineares:** resolução de sistemas da forma `A·x = b`.
- **picoSPICE:** pequeno motor de análise nodal de circuitos.
- **Excitações externas:** aquisição por ADC, com condicionamento de faixa e offset quando necessário.
- **Observação de grandezas simuladas:** saídas PWM combinadas com filtros RC, funcionando como conversores digital-analógicos aproximados (*PWM-DAC*).
- **Controle digital:** entradas de I/O para atuação sobre elementos do tipo `SWITCH`.
- **Execução quase em tempo real:** dependente da complexidade do circuito.
- **Exploração de dois núcleos:** o projeto original menciona uma implementação inicial dual-core na versão 0.3; seu estado atual deve ser confirmado no firmware.

## Hardware e conexões

### Plataforma

A plataforma explicitamente testada na documentação original é a **Raspberry Pi Pico 2**. O repositório contém materiais de hardware na pasta [`HDK/Sch+PCB`](HDK/Sch%2BPCB) e código na pasta [`firmware`](firmware).

### Mapeamento de sinais

| Função | GPIO | Canal / saída |
|---|---|---|
| Entrada analógica | GP26 | ADC0 |
| Entrada analógica | GP27 | ADC1 |
| Entrada analógica | GP28 | ADC2 |
| Saída PWM | GP16 | PWM0A |
| Saída PWM | GP17 | PWM0B |
| Saída PWM | GP18 | PWM1A |
| Saída PWM | GP19 | PWM1B |

O uso de entradas digitais para controle de interruptores é previsto, mas os respectivos pinos não são especificados nesta visão geral. Consulte o firmware e o esquemático antes de conectar o hardware.

### Condicionamento das saídas PWM

O projeto descreve **quatro filtros RC**, cada um com **R = 2,2 kΩ** e **C = 10 nF**, além de um **LM358 como seguidor de tensão** em cada canal.

**Figura 2 — Princípio de uma saída PWM-DAC**

```mermaid
flowchart LR
    P[GPIO com PWM] --> R[Resistor<br/>2,2 kΩ]
    R --> N[Nó filtrado]
    N --> B[Buffer LM358]
    B --> O[Saída analógica aproximada]
    N --- C[Capacitor<br/>10 nF para GND]
```

*Diagrama funcional simplificado: consulte o esquemático para alimentação, ligações e detalhes elétricos reais.*

Para um filtro RC ideal de primeira ordem, a frequência de corte nominal é:

$$
f_c = \frac{1}{2\pi RC} \approx 7{,}23\ \text{kHz}.
$$

Esse valor **não** corresponde à taxa de atualização do simulador nem garante determinada resolução ou qualidade de conversão. Ripple, largura de banda útil, faixa de saída e resposta dinâmica dependem da frequência do PWM, da carga e do circuito analógico.

> **Atenção:** não conecte tensões externas diretamente aos ADCs sem verificar os limites elétricos da placa e o condicionamento necessário. O LM358 também exige análise de alimentação, faixa de modo comum e excursão de saída. Consulte os documentos oficiais dos componentes e os esquemáticos antes de energizar o circuito.

## Como começar

### Requisitos

- Placa **Raspberry Pi Pico 2** e cabo USB adequado.
- Computador com **Visual Studio Code**.
- **Extensão Raspberry Pi Pico** para VS Code e ferramentas de compilação requeridas por ela.
- Hardware de interface, caso deseje utilizar ADCs e saídas PWM-DAC com sinais externos.

### Obtenção do projeto

Clone o repositório ou baixe o código pela interface do GitHub:

```bash
 git clone https://github.com/danielbezerra83/picoHIL.git
 cd picoHIL
```

### Compilação e gravação

1. Instale o VS Code e a extensão Raspberry Pi Pico.
2. Abra ou importe o projeto de firmware disponível em [`firmware/`](firmware/).
3. Configure a plataforma de destino como **Raspberry Pi Pico 2**, conforme as opções oferecidas pelo projeto e pela extensão.
4. Compile o firmware.
5. Grave o binário gerado na placa pelo procedimento suportado pelo seu ambiente.
6. Execute um dos exemplos e confira os sinais com instrumentação apropriada.

> **Nota de reprodução:** o README original não fixa versões de SDK, compilador ou extensão, nem descreve comandos universais de build. Os passos acima são um roteiro geral, não um procedimento validado em todas as máquinas. Antes de compilar, confira os arquivos de configuração e instruções presentes em `firmware/`.

## Motor de simulação picoSPICE

O picoSPICE é descrito como um motor compacto de **análise nodal** apoiado em solucionadores de sistemas lineares:

$$
A\,\mathbf{x}=\mathbf{b}
$$

Nessa representação geral:

- **A** reúne os coeficientes do sistema de equações;
- **x** representa as incógnitas calculadas;
- **b** representa as contribuições das fontes e demais termos conhecidos.

A composição exata das incógnitas, o tratamento dos elementos dinâmicos e os métodos numéricos empregados devem ser consultados no código. **Não se pressupõe aqui um algoritmo específico de integração ou um conjunto completo de elementos SPICE.**

### Elementos e recursos mencionados

| Recurso | Evidência na documentação original |
|---|---|
| Solvers de sistemas lineares | Explicitamente descritos |
| Análise nodal | Explicitamente descrita |
| Fontes internas e excitações via ADC | Demonstradas nos exemplos |
| Circuitos RL e RLC | Demonstrados nos exemplos |
| Interruptores controlados (`SWITCH`) | Mencionados como aplicação de I/O |

Uma futura documentação de referência poderá listar os componentes implementados, suas equações, parâmetros e limitações diretamente a partir do firmware.

## Exemplos experimentais

Os experimentos abaixo são descritos no README original. Para reprodução quantitativa, ainda é necessário publicar os valores completos dos componentes, as configurações de firmware e as condições de medição.

### Exemplo 1 — Circuito RL com duas fontes em série

Um circuito RL recebe a combinação de:

- uma fonte senoidal **interna de 60 Hz**;
- uma fonte **externa adquirida pelo ADC**.

As saídas PWM-DAC permitem observar grandezas calculadas pelo circuito simulado.

**Figura 3 — Estrutura conceitual do experimento RL**

```mermaid
flowchart LR
    S1[Fonte senoidal interna<br/>60 Hz] --> SUM[Associação em série]
    S2[Fonte externa<br/>ADC] --> SUM
    SUM --> RL[Modelo RL no picoSPICE]
    RL --> V[Tensão calculada]
    RL --> I[Corrente no indutor]
    V --> DAC1[PWM-DAC]
    I --> DAC2[PWM-DAC]
```

**Resultados experimentais:** [Resultado da simulação do circuito RL](https://github.com/danielbezerra83/picoHIL/tree/main/images/RLSINEXTv0.png).

Na captura de osciloscópio descrita originalmente:

- **Canal 4 (azul):** tensão externa;
- **Canal 1 (amarelo):** resultado da associação das fontes;
- **Canal 2 (azul-claro):** corrente do indutor emulado, representada por um sinal de saída.

> Para interpretar quantitativamente a corrente, é necessário conhecer a escala de conversão entre a grandeza simulada e a tensão de saída.

### Exemplo 2 — Circuito RLC com excitação externa

O segundo experimento utiliza uma fonte senoidal externa, lida pelo ADC, para excitar um circuito RLC simulado. A documentação original apresenta condições **próximas da frequência de ressonância** e **acima dela**.

**Figura 4 — Estrutura conceitual do experimento RLC**

```mermaid
flowchart LR
    ADC[Fonte senoidal externa<br/>ADC] --> RLC[Modelo RLC no picoSPICE]
    RLC --> IL[Corrente no indutor]
    RLC --> VC[Tensão no capacitor]
    IL --> P1[PWM-DAC]
    VC --> P2[PWM-DAC]
```

**Resultados experimentais:** [Resultado da simulação do circuito RLC - 1](https://github.com/danielbezerra83/picoHIL/tree/main/images/RLCEXTfRESv0.png), condição próxima da ressonância e

[Resultado da simulação do circuito RLC - 2](https://github.com/danielbezerra83/picoHIL/tree/main/images/RLCEXT_AbvfRESv0.png), acima da ressonância.

Na descrição das medições:

- **Canal 4 (azul):** tensão de excitação externa;
- **Canal 1 (amarelo):** corrente no indutor emulado;
- **Canal 2 (azul-claro):** tensão no capacitor emulado.

**Sugestão para evolução dos exemplos:** incluir esquemático, valores de R/L/C, amplitude e frequência da fonte, passo de integração, escalas dos canais e comparação com solução analítica ou simulador de referência.

## Desempenho e limitações

O desempenho depende da topologia e do tamanho do circuito, além das configurações de execução. O README original **não apresenta uma caracterização quantitativa completa**; portanto, não são informadas aqui taxas de simulação, latências, erros numéricos ou limites máximos de nós.

Para caracterização futura, recomenda-se medir:

| Métrica | Como apresentar |
|---|---|
| Tempo por iteração | Média, máximo e dispersão em diferentes circuitos |
| Complexidade do circuito | Número de nós e elementos |
| Passo de simulação | Valor configurado e critério de escolha |
| Erro numérico | Comparação com referência analítica ou simulador validado |
| Latência de entrada/saída | Medição entre aquisição, cálculo e atualização PWM |
| Qualidade do PWM-DAC | Ripple, resposta em frequência e acomodação |

**Tempo quase real não equivale automaticamente a tempo real determinístico.** O atendimento a prazos deve ser demonstrado por medições para cada configuração e caso de uso.

## Organização do repositório

| Caminho | Finalidade |
|---|---|
| [`firmware/`](firmware/) | Código do projeto embarcado |
| [`HDK/Sch+PCB/`](HDK/Sch%2BPCB/) | Materiais de esquemático e placa |
| [`images/`](images/) | Recursos gráficos do projeto |
| [`LICENSE`](LICENSE) | Texto da licença |
| [`README.md`](README.md) | Documentação de entrada |

## Roadmap

Os itens a seguir combinam objetivos já citados no projeto com sugestões de documentação e validação. **Não representam funcionalidades concluídas.**

### Evolução mencionada no projeto

- [ ] Corrigir bugs conhecidos.
- [ ] Explorar suporte a outras plataformas, como STM32, Raspberry Pi Pico de primeira geração e TMS320F28xxx.
- [ ] Ampliar a coleção de exemplos e tipos de circuitos.
- [ ] Evoluir a execução dual-core, separando simulação e comunicação quando aplicável.
- [ ] Investigar o uso de display I²C como pequeno osciloscópio em plataformas dual-core.

### Melhorias de documentação e qualidade sugeridas

- [ ] Publicar uma matriz de componentes efetivamente suportados.
- [ ] Documentar os métodos de solução e integração numérica.
- [ ] Incluir parâmetros completos e esquemáticos dos exemplos.
- [ ] Medir desempenho e precisão com casos de referência.
- [ ] Registrar versões das ferramentas e procedimento reproduzível de compilação.
- [ ] Adicionar testes automatizados e instruções para contribuidores.

## Contribuições, licença e contato

Contribuições são bem-vindas por meio de *issues* e *pull requests* no [GitHub](https://github.com/danielbezerra83/picoHIL). Ao relatar problemas, informe a placa utilizada, a versão do código, o circuito testado, o resultado esperado e o observado.

O projeto está disponibilizado sob a licença **GPL-3.0**. Consulte o arquivo [`LICENSE`](LICENSE) para os termos completos.

**Contato informado no projeto:** daniel.bez.ifce@gmail.com

---

**Boa simulação!**
