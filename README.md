# Convertidor Boost síncrono 12 V → 24 V con control digital en doble lazo

**Electrónica de Potencia (EPW103-1) · Institución Universitaria ITM · 2026-2**

🌐 **Portafolio:** https://maritru732.github.io/Boost-Doble-Lazo-ITM/

Diseño, modelado e implementación de un control en cascada (lazo interno de corriente y lazo externo de tensión) en un Arduino Uno para un convertidor Boost síncrono, orientado a sistemas solares fotovoltaicos. Prototipo experimental a escala.

## Resumen

| Parámetro | Valor |
|---|---|
| Entrada / salida | 12 V → 24 V, carga 100 Ω (5,76 W) |
| Conmutación | 31,25 kHz (Timer1, pin 9) |
| Potencia | 2 × IRF3710 (síncrono), driver IR2110, L = 220 µH, C = 330 µF / 50 V |
| Sensores | ACS712-30A (iL), divisor R3/R4 = 70k/10k (Vo) |
| Control | PI–PI en cascada por cancelación polo-cero, Tustin incremental |
| Lazo de corriente | fci = 500 Hz · Kp = 0,0288 · Ki = 16,10 · Ts = 100 µs |
| Lazo de tensión | fcv = 100 Hz · Kp = 0,4147 · Ki = 13,09 · Ts = 500 µs |
| Lazo abierto (D = 0,5) | Vo = 23,70 V · η = 90,0 % |
| Lazo cerrado (Arduino) | Vo = 23,56 V · iL = 0,41 A · d = 0,52 |

La función de transferencia vo/d tiene un cero en el semiplano derecho (+109 091 rad/s): es de **fase no mínima**. iL/d es de fase mínima, y por eso se usa el control en cascada.

## Contenido del repositorio

```
index.html                 Página del portafolio (GitHub Pages)
img/                       Fotos del montaje, PCB, esquemático y gráficas del diseño
docs/                      Informe final (PDF), esquemático y ruteo de la PCB
codigo/
  Boost_DobleLazo.ino              Firmware del Arduino (PI–PI)
  Boost_Modelo.m                   Modelo en espacio de estados y funciones de transferencia
  Boost_Control_PI_Cancelacion.m   Diseño de los PI por cancelación polo-cero
```

> El script `Boost_Control_PI_Cancelacion.m` usa `fci = 800`. Con `fci = 500` se obtienen las ganancias implementadas en el Arduino.

## Autora

**Mariana Trujillo Mira**, estudiante de último semestre de Ingeniería Electrónica en la Institución Universitaria ITM. Portafolio individual de un proyecto desarrollado en equipo con Jonatan Rodríguez López.

Docente: Juan Pablo Villegas Ceballos
