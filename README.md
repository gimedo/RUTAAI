# ⛽ RutaAI — Optimización de Ruteos de Combustible

**Planta TLP Villeta → Estaciones de Servicio · Paraguay**
**Versión 2.0 · Basado en Ruteo 910 Real (20/04/2026)**

---

## Inicio Rápido

```bash
cd rutaai
python3 -m venv venv
source venv/bin/activate          # Linux/Mac
# venv\Scripts\activate          # Windows

pip install -r requirements.txt
python app.py
```

Abrir → **http://localhost:5000**

---

## Estructura del Proyecto

```
rutaai/
├── app.py                  # Backend Flask (API + Optimizador)
├── requirements.txt        # Dependencias Python
├── README.md               # Este archivo
└── static/
    └── index.html          # Frontend (Mapa + Panel dual)
```

## Reglas de Negocio Implementadas

| # | Regla | Detalle |
|---|-------|---------|
| R1 | Size pedido → camión | Pedido GR solo en camión GR |
| **R2** | **★ Cliente CH → solo camión CH** | **Camión GR no entra en estación chica** |
| R3 | Emblema | No mezclar SHELL y BR en mismo camión |
| R4 | Capacidad | No exceder capacidad del camión |
| R5 | Camión prohibido | Respetar restricciones de observaciones |

## API Endpoints

| Método | Ruta | Descripción |
|--------|------|-------------|
| GET | `/api/planta` | Coordenadas de la planta |
| GET | `/api/camiones` | Flota completa |
| GET | `/api/pedidos` | Pedidos del ruteo 910 |
| GET | `/api/productos` | Catálogo de productos |
| GET | `/api/ruteo910` | Ruteo manual con métricas |
| POST | `/api/optimizar` | Ejecuta optimización IA |
| GET | `/api/comparar` | Compara manual vs optimizado |

## Stack

- **Backend**: Python 3.12, Flask, scikit-learn, pandas, numpy
- **Frontend**: HTML5, CSS3, JavaScript, Leaflet.js 1.9.4, CartoDB tiles
# RUTAAI
