# 🤖 Atom — Robô de Sumô Autônomo (500g)

> Primeiro protótipo de robô de sumô autônomo desenvolvido para competições como o TRIF 2025 e a RSM.

![Status](https://img.shields.io/badge/Status-Descontinuado%20%2F%20Prot%C3%B3tipo-orange) ![Categoria](https://img.shields.io/badge/Categoria-Mini%20Sum%C3%B4%20\(500g\)-blue) ![Microcontrolador](https://img.shields.io/badge/MCU-Arduino%20Nano-00979D)

---

## 📋 Visão Geral

O **Atom** foi o primeiro protótipo da categoria Sumô Auto, projetado com um peso final aproximado entre **480 g e 490 g**. O objetivo inicial era testar uma arquitetura híbrida de tração com quatro motores e diferentes rotações para maximizar o empuxo durante o combate.

---

## ⚙️ Especificações Técnicas (Hardware)

| Componente | Especificação |
| :--- | :--- |
| **Peso** | \~480 g a 490 g |
| **Microcontrolador** | Arduino Nano |
| **Sensores de Oponente** | 3x Sharp GP2Y0A41SK0F (IR) |
| **Sensores de Linha** | 2x QRE1113 |
| **Motores** | 2 pares de motores JGA (1 par de 500 RPM + 1 par de 12 RPM) |
| **Rodas** | Stick Max (32 mm) |
| **Drivers de Motor** | 1x DRV8833 e 1x TB6612FNG\* |
| **Alimentação** | 2x baterias de cigarro eletrônico 3,7 V (baixa voltagem) |

> *\*Nota de projeto: O driver TB6612FNG foi adicionado especificamente devido à falta de entradas PWM disponíveis, já que a maioria era ocupada pelo DRV8833.*

---

## 🧠 Estratégia de Combate

A estratégia consistia em usar o par de motores de **500 RPM** para locomoção e busca. Quando o oponente era alinhado com o sensor IR Sharp, o segundo par de motores (**12 RPM**) era acionado com o objetivo de gerar mais empuxo e um comportamento mais competitivo.

---

## 🖼️ Chassi e Modelagem CAD

*(Substitua os caminhos abaixo pelos links/arquivos das imagens salvas no seu repositório)*

| Vista Lateral | Vista em Perspectiva |
| :---: | :---: |
| ![Vista Lateral Atom](docs/images/atom_lateral.png) | ![Vista em Perspectiva Atom](docs/images/atom_perspectiva.png) |

---

## 📊 Análise de Desempenho e Lições Aprendidas

Apesar de ter apresentado um desempenho muito satisfatório no **TRIF de 2025**, o Atom teve um desempenho abaixo do esperado na **RSM**.

### Pontos Críticos Identificados:

* **Redução de peso na eletrônica:** O robô perdeu cerca de 80 g a 90 g ao substituir uma placa perfurada personalizada por uma PCB.
* **Incompatibilidade de RPM:** A estratégia não pôde ser aplicada em seu potencial máximo porque o par de motores de 12 RPM atuava como um freio para o par de 500 RPM, exigindo a troca por motores de rotação próxima.
* **Comportamento "Kamikaze":** Por falta de refinamento na programação e no chassi, o robô apresentou um comportamento agressivo não previsto. As prováveis causas são o uso de `delay` no código (para diagnosticar o estado da máquina) e o fato de não se ter considerado o padrão de leitura em cone dos sensores IR.
* **Atrito no chassi:** O assoalho rente ao chão foi projetado para evitar ser rampado, mas acabou prejudicando a movimentação e dificultando testes em arenas caseiras.
* **Tração dupla ineficaz:** Na prática, a utilização de dois pares de motores não apresentou diferença real de desempenho.

### Conclusão

Para um primeiro protótipo, o resultado foi decente, mas abaixo do esperado — servindo como base fundamental para o desenvolvimento do seu sucessor, o **\[Qmega\]**.

---

## 👥 Autores e Créditos

* **Arthur Hirury Hwang Bo** — Modelagem 3D, Mecânica e Eletrônica