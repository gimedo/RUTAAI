#!/usr/bin/env python3
"""
RutaAI v3.1 — OR-Tools CVRP + OSRM (distancias reales)
Solo 2 restricciones fisicas:
  R1: Litros <= Capacidad
  R2: Camion GR no entra en estacion CH
"""
import math, json, requests, time
from flask import Flask, jsonify, request as flask_request, send_from_directory
from flask_cors import CORS
import numpy as np
from ortools.constraint_solver import routing_enums_pb2, pywrapcp

app = Flask(__name__, static_folder='static')
CORS(app)

OSRM_BASE = "https://router.project-osrm.org"
OSRM_TIMEOUT = 30

PLANTA = {"nombre":"Terminales y Logistica Portuaria S.A. (Planta TLP Villeta)","codigo":"TLP","lat":-25.61365274020166,"lon":-57.60589670341964}

PRODUCTOS = {
    "f1500":{"nombre":"Shell V-Power Nafta","color":"#003CBB","emblema":"SHELL"},
    "f1501":{"nombre":"Shell Formula Super","color":"#FBCE07","emblema":"SHELL"},
    "f1502":{"nombre":"Shell Formula Regular","color":"#DD1D21","emblema":"SHELL"},
    "f1503":{"nombre":"Shell V-Power Diesel","color":"#008443","emblema":"SHELL"},
    "f1504":{"nombre":"Shell Evolux Diesel","color":"#cccccc","emblema":"SHELL"},
    "f1506":{"nombre":"Shell Alcohol","color":"#404040","emblema":"SHELL"},
    "f1530":{"nombre":"GO III B2B","color":"#888888","emblema":"SHELL"},
    "f0001":{"nombre":"BR Diesel Next 50","color":"#eeeeee","emblema":"BR"},
    "f0002":{"nombre":"BR Nafta Full 93","color":"#FBCE07","emblema":"BR"},
    "f0003":{"nombre":"BR Nafta Super 97","color":"#003CBB","emblema":"BR"}
}

CAMIONES = [
    {"id":"501","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"507","capacidad":35000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"508","capacidad":35000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"509","capacidad":38000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":2},
    {"id":"510","capacidad":35000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000],"isla":2},
    {"id":"511","capacidad":38000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"512","capacidad":35000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000],"isla":5},
    {"id":"513","capacidad":35000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"523","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"524","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"530","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"535","capacidad":25000,"tipo":"CH","tanques":[5000,5000,5000,5000,5000],"isla":1},
    {"id":"536","capacidad":22000,"tipo":"CH","tanques":[5000,5000,5000,7000],"isla":2},
    {"id":"537","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"539","capacidad":38000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"541","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":4},
    {"id":"543","capacidad":38000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"544","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"545","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":4},
    {"id":"546","capacidad":38000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":4},
    {"id":"547","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":4},
    {"id":"549","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"551","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":2},
    {"id":"554","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"555","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"556","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":2},
    {"id":"557","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":3},
    {"id":"558","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":2},
    {"id":"559","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"561","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":1},
    {"id":"562","capacidad":39000,"tipo":"GR","tanques":[9000,5000,5000,5000,5000,5000,5000],"isla":4},
    {"id":"563","capacidad":22000,"tipo":"CH","tanques":[5000,5000,5000,7000],"isla":7}
]
CAMIONES_MAP = {c["id"]: c for c in CAMIONES}

PEDIDOS_910 = [
    {"code":"127548","cliente_id":"0108","nombre":"RODANTES S.A.","lat":-25.362819,"lon":-57.565680,"destino":"001","litros":5000,"productos":{"f1504":5000},"horario":"08:30","isla":1,"camion":"543","prioridad":0,"size":"GR","distancia":28.18,"obs":"","cliente_size":"GR"},
    {"code":"127530","cliente_id":"0047.2","nombre":"ESTACION BAHIA (Puerto Caacupemi)","lat":-25.232747,"lon":-57.570070,"destino":"001","litros":15000,"productos":{"f1501":10000,"f1504":5000},"horario":"08:30","isla":1,"camion":"543","prioridad":0,"size":"GR","distancia":42.51,"obs":"FORMULA SUPER EN 2 CARGAS DE 5.000L","cliente_size":"GR"},
    {"code":"127539","cliente_id":"0047.38","nombre":"ESTACION BAHIA (2000)","lat":-25.307374,"lon":-57.553733,"destino":"001","litros":18000,"productos":{"f1500":8000,"f1501":5000,"f1503":5000},"horario":"08:30","isla":1,"camion":"543","prioridad":0,"size":"GR","distancia":34.46,"obs":"","cliente_size":"GR"},
    {"code":"127458","cliente_id":"4165.3","nombre":"Esur Group (Las Piedras)","lat":-25.422251,"lon":-57.404820,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"07:30","isla":4,"camion":"536","prioridad":0,"size":"CH","distancia":29.33,"obs":"","cliente_size":"CH"},
    {"code":"127481","cliente_id":"1000.24","nombre":"COMBUBAR (San Martin)","lat":-25.288014,"lon":-57.572470,"destino":"001","litros":10000,"productos":{"f1500":5000,"f1503":5000},"horario":"07:30","isla":4,"camion":"536","prioridad":0,"size":"CH","distancia":36.36,"obs":"","cliente_size":"CH"},
    {"code":"127509","cliente_id":"1000.66","nombre":"COMBUBAR (Don Bosco)","lat":-25.313944,"lon":-57.528706,"destino":"001","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"07:30","isla":4,"camion":"536","prioridad":0,"size":"CH","distancia":34.22,"obs":"NO PROGRAMAR MOVIL 563 GUARANI FLY","cliente_size":"GR"},
    {"code":"127531","cliente_id":"0047.12","nombre":"ESTACION BAHIA (M.R. Alonso)","lat":-25.217142,"lon":-57.530536,"destino":"001","litros":35000,"productos":{"f1500":10000,"f1501":10000,"f1503":5000,"f1504":10000},"horario":"07:30","isla":2,"camion":"509","prioridad":0,"size":"GR","distancia":44.73,"obs":"","cliente_size":"GR"},
    {"code":"127543","cliente_id":"0047.20","nombre":"ESTACION BAHIA (Limpio)","lat":-25.186807,"lon":-57.495954,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"06:30","isla":2,"camion":"539","prioridad":0,"size":"GR","distancia":48.73,"obs":"","cliente_size":"GR"},
    {"code":"127529","cliente_id":"3442","nombre":"Zusa S.A.C.I. - Emboscada","lat":-25.123448,"lon":-57.355583,"destino":"001","litros":10000,"productos":{"f1501":5000,"f1503":5000},"horario":"06:30","isla":2,"camion":"539","prioridad":1,"size":"GR","distancia":60.03,"obs":"","cliente_size":"GR"},
    {"code":"127526","cliente_id":"0047.23","nombre":"ESTACION BAHIA (Surubi'i)","lat":-25.191658,"lon":-57.505925,"destino":"001","litros":23000,"productos":{"f1500":5000,"f1501":8000,"f1503":5000,"f1504":5000},"horario":"06:30","isla":2,"camion":"539","prioridad":1,"size":"GR","distancia":47.99,"obs":"DESCARGA POR LA MANANA","cliente_size":"GR"},
    {"code":"127523","cliente_id":"1000.40","nombre":"COMBUBAR (Acceso Sur)","lat":-25.345958,"lon":-57.577947,"destino":"001","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"07:30","isla":3,"camion":"530","prioridad":0,"size":"GR","distancia":29.90,"obs":"","cliente_size":"GR"},
    {"code":"127542","cliente_id":"4211.3","nombre":"San Joaquin (Santa Rosa)","lat":-25.289984,"lon":-57.592436,"destino":"001","litros":15000,"productos":{"f1500":5000,"f1501":5000,"f1503":5000},"horario":"07:30","isla":3,"camion":"530","prioridad":0,"size":"CH","distancia":36.02,"obs":"","cliente_size":"CH"},
    {"code":"127521","cliente_id":"0047.41","nombre":"ESTACION BAHIA (Caacupe)","lat":-25.386171,"lon":-57.143420,"destino":"002","litros":5000,"productos":{"f1501":5000},"horario":"08:30","isla":3,"camion":"563","prioridad":0,"size":"GR","distancia":52.86,"obs":"","cliente_size":"GR"},
    {"code":"127519","cliente_id":"1000.41","nombre":"COMBUBAR (Caacupe)","lat":-25.382561,"lon":-57.136121,"destino":"002","litros":5000,"productos":{"f1501":5000},"horario":"08:30","isla":3,"camion":"563","prioridad":0,"size":"GR","distancia":53.70,"obs":"","cliente_size":"GR"},
    {"code":"127518","cliente_id":"1000.42","nombre":"COMBUBAR (Villeta)","lat":-25.512138,"lon":-57.537295,"destino":"001","litros":10000,"productos":{"f1504":10000},"horario":"07:30","isla":1,"camion":"501","prioridad":1,"size":"GR","distancia":13.22,"obs":"DESCARGA POR LA MANANA","cliente_size":"GR"},
    {"code":"127537","cliente_id":"4211.2","nombre":"San Joaquin (Luque)","lat":-25.289984,"lon":-57.526554,"destino":"001","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"07:30","isla":1,"camion":"501","prioridad":0,"size":"GR","distancia":36.86,"obs":"","cliente_size":"GR"},
    {"code":"127535","cliente_id":"4211.1","nombre":"San Joaquin (Aregua)","lat":-25.296674,"lon":-57.422998,"destino":"001","litros":17000,"productos":{"f1501":17000},"horario":"07:30","isla":1,"camion":"501","prioridad":0,"size":"GR","distancia":39.74,"obs":"","cliente_size":"GR"},
    {"code":"127499","cliente_id":"1381","nombre":"3SV Aguaray S.A.","lat":-23.273449,"lon":-55.542989,"destino":"002","litros":35000,"productos":{"f1501":15000,"f1503":5000,"f1504":15000},"horario":"06:30","isla":4,"camion":"562","prioridad":0,"size":"GR","distancia":333.63,"obs":"FAVOR CARGAR PRIMERA HORA","cliente_size":"GR"},
    {"code":"127476","cliente_id":"1000.39","nombre":"COMBUBAR (San Bernardino)","lat":-25.304601,"lon":-57.298089,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"08:30","isla":3,"camion":"563","prioridad":0,"size":"GR","distancia":46.22,"obs":"","cliente_size":"GR"},
    {"code":"127540","cliente_id":"4211.4","nombre":"San Joaquin (Ypacarai)","lat":-25.380231,"lon":-57.248884,"destino":"001","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"08:30","isla":3,"camion":"563","prioridad":0,"size":"GR","distancia":44.24,"obs":"","cliente_size":"GR"},
    {"code":"127467","cliente_id":"1000.38","nombre":"COMBUBAR (Itanara)","lat":-25.299948,"lon":-57.503378,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"08:30","isla":2,"camion":"546","prioridad":0,"size":"GR","distancia":36.37,"obs":"","cliente_size":"GR"},
    {"code":"127544","cliente_id":"0047.52","nombre":"ESTACION BAHIA (Nemby 2)","lat":-25.408473,"lon":-57.542049,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"08:30","isla":2,"camion":"546","prioridad":0,"size":"GR","distancia":23.70,"obs":"","cliente_size":"GR"},
    {"code":"127532","cliente_id":"0047.37","nombre":"ESTACION BAHIA (America)","lat":-25.394383,"lon":-57.544349,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"08:30","isla":2,"camion":"546","prioridad":0,"size":"GR","distancia":25.15,"obs":"","cliente_size":"GR"},
    {"code":"127475","cliente_id":"4169.1","nombre":"Nestor Ferrer Miranda","lat":-25.346522,"lon":-57.526178,"destino":"001","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"08:30","isla":2,"camion":"546","prioridad":1,"size":"GR","distancia":30.76,"obs":"INGRESAR POR AV. AVELINO MARTINEZ CON CODO LARGO","cliente_size":"GR"},
    {"code":"127541","cliente_id":"0047.40","nombre":"ESTACION BAHIA (San Lorenzo)","lat":-25.341772,"lon":-57.503535,"destino":"001","litros":14000,"productos":{"f1500":5000,"f1501":9000},"horario":"08:30","isla":2,"camion":"546","prioridad":0,"size":"GR","distancia":31.93,"obs":"","cliente_size":"GR"},
    {"code":"127463","cliente_id":"1000.28","nombre":"COMBUBAR (Chaco)","lat":-25.294451,"lon":-57.592285,"destino":"001","litros":39000,"productos":{"f1500":14000,"f1501":15000,"f1503":10000},"horario":"06:30","isla":3,"camion":"561","prioridad":1,"size":"GR","distancia":35.52,"obs":"PRIORIDAD - DESCARGA POR LA MANANA","cliente_size":"GR"},
    {"code":"127394","cliente_id":"0018","nombre":"Roberto Caballero Marin","lat":-25.494589,"lon":-57.467285,"destino":"001","litros":10000,"productos":{"f1504":10000},"horario":"06:30","isla":1,"camion":"523","prioridad":0,"size":"GR","distancia":19.20,"obs":"","cliente_size":"GR"},
    {"code":"127524","cliente_id":"1000.23","nombre":"COMBUBAR (Ciclovia)","lat":-25.300609,"lon":-57.566246,"destino":"001","litros":29000,"productos":{"f1500":14000,"f1501":10000,"f1503":5000},"horario":"06:30","isla":1,"camion":"523","prioridad":1,"size":"GR","distancia":35.04,"obs":"PRIORIDAD - DESCARGA POR LA MANANA","cliente_size":"GR"},
    {"code":"127559","cliente_id":"1676.2","nombre":"Las Tacuaras S.A.","lat":-25.558692,"lon":-57.553878,"destino":"001","litros":10000,"productos":{"f1530":10000},"horario":"17:30","isla":1,"camion":"524","prioridad":1,"size":"GR","distancia":8.04,"obs":"VENTANA HORARIA 06:00-11:00hs","cliente_size":"GR"},
    {"code":"127603","cliente_id":"1000.42b","nombre":"COMBUBAR (Villeta) #2","lat":-25.512138,"lon":-57.537295,"destino":"001","litros":10000,"productos":{"f1504":10000},"horario":"17:30","isla":1,"camion":"524","prioridad":0,"size":"GR","distancia":13.22,"obs":"DESCARGA POR LA MANANA","cliente_size":"GR"},
    {"code":"127613","cliente_id":"1000.21","nombre":"COMBUBAR (Ita Enramada)","lat":-25.359204,"lon":-57.645056,"destino":"001","litros":19000,"productos":{"f1500":5000,"f1501":9000,"f1503":5000},"horario":"17:30","isla":1,"camion":"524","prioridad":1,"size":"GR","distancia":28.57,"obs":"PRIORIDAD - DESCARGA POR LA MANANA","cliente_size":"GR"},
    {"code":"127630","cliente_id":"0146.12","nombre":"GENERAL SANTOS (San Lorenzo II)","lat":-25.345014,"lon":-57.498220,"destino":"001","litros":5000,"productos":{"f1501":5000},"horario":"16:30","isla":3,"camion":"554","prioridad":0,"size":"GR","distancia":31.77,"obs":"","cliente_size":"GR"},
    {"code":"127623","cliente_id":"0047.49","nombre":"ESTACION BAHIA (Itaugua 4)","lat":-25.394548,"lon":-57.356391,"destino":"001","litros":9000,"productos":{"f1501":9000},"horario":"16:30","isla":3,"camion":"554","prioridad":0,"size":"GR","distancia":34.94,"obs":"","cliente_size":"GR"},
    {"code":"127520","cliente_id":"1000.63","nombre":"COMBUBAR (Eusebio Ayala)","lat":-25.383001,"lon":-56.970975,"destino":"002","litros":10000,"productos":{"f1501":5000,"f1503":5000},"horario":"16:30","isla":3,"camion":"554","prioridad":0,"size":"GR","distancia":68.69,"obs":"","cliente_size":"GR"},
    {"code":"127580","cliente_id":"1000.34","nombre":"COMBUBAR (Ypacarai)","lat":-25.403568,"lon":-57.296070,"destino":"001","litros":15000,"productos":{"f1501":10000,"f1503":5000},"horario":"16:30","isla":3,"camion":"554","prioridad":0,"size":"GR","distancia":38.89,"obs":"FORMULA SUPER EN 2 CARGAS DE 5.000L","cliente_size":"GR"},
    {"code":"127506","cliente_id":"0184","nombre":"MARTINEZ SAMUDIO, ELISEO","lat":-25.715741,"lon":-56.407276,"destino":"002","litros":10000,"productos":{"f1501":5000,"f1503":5000},"horario":"16:30","isla":2,"camion":"551","prioridad":0,"size":"GR","distancia":120.67,"obs":"","cliente_size":"GR"},
    {"code":"127572","cliente_id":"1730.3","nombre":"Aguila Group - Simon Bolivar","lat":-25.052033,"lon":-56.326135,"destino":"002","litros":10000,"productos":{"f1501":10000},"horario":"16:30","isla":2,"camion":"551","prioridad":1,"size":"GR","distancia":142.98,"obs":"","cliente_size":"GR"},
    {"code":"127495","cliente_id":"1795","nombre":"Alberto Urbieta Armoa","lat":-24.735035,"lon":-56.022626,"destino":"002","litros":19000,"productos":{"f1501":14000,"f1504":5000},"horario":"16:30","isla":2,"camion":"551","prioridad":0,"size":"GR","distancia":186.89,"obs":"","cliente_size":"GR"},
    {"code":"127560","cliente_id":"3653.1","nombre":"LT S.A - Mariano R. Alonso","lat":-25.201524,"lon":-57.527031,"destino":"001","litros":39000,"productos":{"f1530":39000},"horario":"16:30","isla":1,"camion":"559","prioridad":0,"size":"GR","distancia":46.51,"obs":"","cliente_size":"GR"},
    {"code":"127602","cliente_id":"0047.21","nombre":"ESTACION BAHIA (Loma Plata)","lat":-22.405385,"lon":-59.837458,"destino":"002","litros":15000,"productos":{"f1500":5000,"f1501":5000,"f1502":5000},"horario":"14:30","isla":2,"camion":"510","prioridad":0,"size":"GR","distancia":422.64,"obs":"","cliente_size":"GR"},
    {"code":"127504","cliente_id":"1000.61","nombre":"COMBUBAR (Mcal Estigarribia)","lat":-22.021729,"lon":-60.598948,"destino":"002","litros":20000,"productos":{"f1501":5000,"f1503":5000,"f1504":10000},"horario":"14:30","isla":2,"camion":"510","prioridad":0,"size":"GR","distancia":502.17,"obs":"","cliente_size":"GR"},
    {"code":"127452","cliente_id":"4046.1","nombre":"Andrei Dos Santos Alves","lat":-23.974112,"lon":-55.033429,"destino":"002","litros":10000,"productos":{"f0001":5000,"f0002":5000},"horario":"13:30","isla":3,"camion":"513","prioridad":0,"size":"GR","distancia":317.27,"obs":"","cliente_size":"GR"},
    {"code":"127586","cliente_id":"0047.16","nombre":"ESTACION BAHIA (La Paloma)","lat":-24.128834,"lon":-54.610953,"destino":"002","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"13:30","isla":3,"camion":"513","prioridad":0,"size":"GR","distancia":344.29,"obs":"","cliente_size":"GR"},
    {"code":"127556","cliente_id":"1000.70","nombre":"COMBUBAR (Katuete)","lat":-24.249394,"lon":-54.764750,"destino":"002","litros":15000,"productos":{"f1501":5000,"f1503":5000,"f1504":5000},"horario":"13:30","isla":3,"camion":"513","prioridad":0,"size":"GR","distancia":324.15,"obs":"","cliente_size":"GR"},
    {"code":"127391","cliente_id":"4427.1","nombre":"Ferpeis E.A.S","lat":-25.336763,"lon":-57.561836,"destino":"001","litros":5000,"productos":{"f1500":5000},"horario":"14:30","isla":1,"camion":"535","prioridad":0,"size":"CH","distancia":31.10,"obs":"","cliente_size":"CH"},
    {"code":"127291","cliente_id":"1566.3","nombre":"Eladia S.A.E. - Nucleo 4","lat":-24.938892,"lon":-58.091653,"destino":"002","litros":20000,"productos":{"f1530":20000},"horario":"14:30","isla":1,"camion":"535","prioridad":1,"size":"GR","distancia":89.53,"obs":"VENTANA MAN 07:00-11:30 / TARDE 13:00-19:00","cliente_size":"GR"},
    {"code":"127513","cliente_id":"1000.49","nombre":"COMBUBAR (Calle 6000)","lat":-24.585792,"lon":-56.401398,"destino":"002","litros":5000,"productos":{"f1504":5000},"horario":"13:30","isla":2,"camion":"558","prioridad":0,"size":"GR","distancia":166.65,"obs":"","cliente_size":"GR"},
    {"code":"127510","cliente_id":"1000.50","nombre":"COMBUBAR (Azotey)","lat":-23.320540,"lon":-56.488959,"destino":"002","litros":10000,"productos":{"f1501":5000,"f1504":5000},"horario":"13:30","isla":2,"camion":"558","prioridad":0,"size":"GR","distancia":278.91,"obs":"","cliente_size":"GR"},
    {"code":"127512","cliente_id":"1000.54","nombre":"COMBUBAR (Santa Rosa Km263)","lat":-23.814756,"lon":-56.509404,"destino":"002","litros":10000,"productos":{"f1501":5000,"f1504":5000},"horario":"13:30","isla":2,"camion":"558","prioridad":0,"size":"GR","distancia":228.64,"obs":"","cliente_size":"GR"},
    {"code":"127511","cliente_id":"1000.53","nombre":"COMBUBAR (Cororoi)","lat":-23.813846,"lon":-56.508839,"destino":"002","litros":14000,"productos":{"f1501":9000,"f1502":5000},"horario":"13:30","isla":2,"camion":"558","prioridad":0,"size":"GR","distancia":228.76,"obs":"","cliente_size":"GR"},
    {"code":"127327","cliente_id":"2553.1","nombre":"Brican S.A.","lat":-25.486487,"lon":-54.792717,"destino":"002","litros":5000,"productos":{"f1501":5000},"horario":"09:30","isla":1,"camion":"508","prioridad":0,"size":"GR","distancia":282.57,"obs":"","cliente_size":"GR"},
    {"code":"127345","cliente_id":"2130.8","nombre":"Julieta Antico - San Jose","lat":-25.514858,"lon":-54.646388,"destino":"002","litros":10000,"productos":{"f1500":5000,"f1501":5000},"horario":"09:30","isla":1,"camion":"508","prioridad":0,"size":"GR","distancia":297.06,"obs":"","cliente_size":"GR"},
    {"code":"127545","cliente_id":"0047.43","nombre":"ESTACION BAHIA (CDE)","lat":-25.508904,"lon":-54.616743,"destino":"002","litros":20000,"productos":{"f1501":10000,"f1502":5000,"f1504":5000},"horario":"09:30","isla":1,"camion":"508","prioridad":0,"size":"GR","distancia":300.07,"obs":"","cliente_size":"GR"},
    {"code":"127516","cliente_id":"1000.60","nombre":"COMBUBAR (Pilar Centro)","lat":-26.857412,"lon":-58.298383,"destino":"002","litros":10000,"productos":{"f1501":10000},"horario":"13:30","isla":1,"camion":"511","prioridad":0,"size":"GR","distancia":136.65,"obs":"ACOPLAR CON MAO PILAR","cliente_size":"GR"}
]

# ═══════════════════════════════════════════════════
def haversine(lat1, lon1, lat2, lon2):
    R = 6371; dlat, dlon = math.radians(lat2-lat1), math.radians(lon2-lon1)
    a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1))*math.cos(math.radians(lat2))*math.sin(dlon/2)**2
    return R * 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))

def estimar_tiempo(dist_km, dur_s=None):
    if dur_s: return round(dur_s/60+20, 1)
    return round((dist_km/45)*60+20, 1)

_osrm_cache = {}
def osrm_table(locs):
    ck = str([(round(a,5),round(b,5)) for a,b in locs])
    if ck in _osrm_cache: print("  OSRM: cache"); return _osrm_cache[ck]
    coords = ";".join(f"{lon},{lat}" for lat,lon in locs)
    url = f"{OSRM_BASE}/table/v1/driving/{coords}?annotations=distance,duration"
    try:
        print(f"  OSRM: tabla {len(locs)}x{len(locs)}...")
        r = requests.get(url, timeout=OSRM_TIMEOUT); d = r.json()
        if d.get("code")!="Ok": print(f"  OSRM err: {d.get('code')}"); return None, None
        di = [[int(round(v)) for v in row] for row in d["distances"]]
        du = [[int(round(v)) for v in row] for row in d["durations"]]
        _osrm_cache[ck] = (di, du)
        print(f"  OSRM: OK — ej: {di[0][1]/1000:.1f} km")
        return di, du
    except Exception as e: print(f"  OSRM fallo: {e}"); return None, None

def build_distance_matrix(pedidos):
    locs = [(PLANTA["lat"], PLANTA["lon"])] + [(p["lat"],p["lon"]) for p in pedidos]
    di, du = osrm_table(locs)
    if di: return di, du, "osrm"
    print("  Fallback: Haversine")
    n = len(locs); md, mt = [], []
    for i in range(n):
        rd, rt = [], []
        for j in range(n):
            if i==j: rd.append(0); rt.append(0)
            else:
                d = haversine(locs[i][0],locs[i][1],locs[j][0],locs[j][1])
                rd.append(int(d*1000)); rt.append(int((d/45)*3600))
        md.append(rd); mt.append(rt)
    return md, mt, "haversine"

# ═══════════════════════════════════════════════════
class RutaOptimizer:
    def __init__(self, pedidos, camiones, time_limit=30):
        self.pedidos = pedidos; self.camiones = camiones
        self.time_limit = time_limit; self.alertas = []
        self.dist_src = "haversine"; self.dm = None; self.tm = None

    def optimizar(self):
        np_ = len(self.pedidos); nv = len(self.camiones)
        self.dm, self.tm, self.dist_src = build_distance_matrix(self.pedidos)
        self.alertas.append({"tipo":"info" if self.dist_src=="osrm" else "warning",
            "mensaje":f"Distancias: {'OSRM (carretera real)' if self.dist_src=='osrm' else 'Haversine (linea recta)'}"})
        mgr = pywrapcp.RoutingIndexManager(np_+1, nv, 0)
        rt = pywrapcp.RoutingModel(mgr)
        dm = self.dm
        def dcb(fi,ti): return dm[mgr.IndexToNode(fi)][mgr.IndexToNode(ti)]
        ci = rt.RegisterTransitCallback(dcb); rt.SetArcCostEvaluatorOfAllVehicles(ci)
        dem = [0]+[p["litros"] for p in self.pedidos]
        def demcb(fi): return dem[mgr.IndexToNode(fi)]
        di = rt.RegisterUnaryTransitCallback(demcb)
        rt.AddDimensionWithVehicleCapacity(di, 0, [c["capacidad"] for c in self.camiones], True, 'Cap')
        gv = [v for v,c in enumerate(self.camiones) if c["tipo"]=="GR"]
        for i,p in enumerate(self.pedidos):
            if p.get("cliente_size")=="CH":
                idx = mgr.NodeToIndex(i+1)
                for v in gv: rt.VehicleVar(idx).RemoveValue(v)
        for v in range(nv): rt.SetFixedCostOfVehicle(400_000, v)
        for i in range(np_): rt.AddDisjunction([mgr.NodeToIndex(i+1)], 10_000_000)
        pr = pywrapcp.DefaultRoutingSearchParameters()
        pr.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
        pr.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
        pr.time_limit.seconds = self.time_limit; pr.log_search = True
        print(f"  OR-Tools: {np_} ped, {nv} veh, {self.time_limit}s")
        sol = rt.SolveWithParameters(pr)
        if not sol: self.alertas.append({"tipo":"error","mensaje":"Sin solucion"}); return self._vacio()
        return self._ext(mgr, rt, sol)

    def _ext(self, mgr, rt, sol):
        rutas = []
        for v in range(len(self.camiones)):
            idx = rt.Start(v); peds = []; nodes = [0]
            while not rt.IsEnd(idx):
                n = mgr.IndexToNode(idx)
                if n > 0: peds.append(self.pedidos[n-1]); nodes.append(n)
                idx = sol.Value(rt.NextVar(idx))
            nodes.append(0)
            if not peds: continue
            cam = self.camiones[v]; litros = sum(p["litros"] for p in peds)
            util = round((litros/cam["capacidad"])*100, 1)
            paradas = []; km_tot = 0
            for pi in range(len(nodes)-1):
                fn, tn = nodes[pi], nodes[pi+1]
                tramo_km = self.dm[fn][tn]/1000; dur_s = self.tm[fn][tn] if self.tm else None
                km_tot += tramo_km
                if tn > 0:
                    pidx = sum(1 for x in nodes[1:pi+2] if x > 0) - 1
                    if pidx < len(peds):
                        p = peds[pidx]
                        paradas.append({"orden":len(paradas)+1,"code":p["code"],"nombre":p["nombre"],
                            "litros":p["litros"],"productos":p["productos"],
                            "distancia_tramo":round(tramo_km,2),"km_acumulado":round(km_tot,2),
                            "tiempo_estimado_min":estimar_tiempo(tramo_km, dur_s),
                            "prioridad":p["prioridad"],"obs":p.get("obs",""),
                            "lat":p["lat"],"lon":p["lon"],"cliente_size":p.get("cliente_size","GR")})
            km_r = sum(pa["distancia_tramo"] for pa in paradas); km_ret = km_tot - km_r
            rutas.append({"camion_id":cam["id"],"camion_tipo":cam["tipo"],"camion_capacidad":cam["capacidad"],
                "metricas":{"litros_total":litros,"utilizacion_pct":util,"km_ruta":round(km_r,2),
                    "km_retorno":round(km_ret,2),"km_total":round(km_tot,2),"paradas":len(paradas),
                    "fuente_distancias":self.dist_src,
                    "destino":"001" if all(p["destino"]=="001" for p in peds) else ("002" if all(p["destino"]=="002" for p in peds) else "MIXTO")},
                "paradas":paradas})
        for r in rutas:
            if r["metricas"]["utilizacion_pct"] < 70:
                self.alertas.append({"tipo":"warning","mensaje":f"Camion {r['camion_id']}: {r['metricas']['utilizacion_pct']}%"})
        asig = {p["code"] for r in rutas for p in r["paradas"]}
        np2 = [p for p in self.pedidos if p["code"] not in asig]
        tl = sum(r["metricas"]["litros_total"] for r in rutas)
        tk = sum(r["metricas"]["km_total"] for r in rutas)
        au = round(np.mean([r["metricas"]["utilizacion_pct"] for r in rutas]),1) if rutas else 0
        return {"rutas":sorted(rutas, key=lambda r:-r["metricas"]["utilizacion_pct"]),
            "metricas_globales":{"total_pedidos":len(self.pedidos),"pedidos_asignados":len(self.pedidos)-len(np2),
                "pedidos_no_planificados":len(np2),"camiones_usados":len(rutas),"total_litros":tl,
                "total_km":round(tk,2),"utilizacion_promedio":au,"fuente_distancias":self.dist_src},
            "no_planificados":[{"code":p["code"],"nombre":p["nombre"],"motivo":"No asignado"} for p in np2],
            "alertas":self.alertas}

    def _vacio(self):
        return {"rutas":[],"metricas_globales":{"total_pedidos":len(self.pedidos),"pedidos_asignados":0,
            "pedidos_no_planificados":len(self.pedidos),"camiones_usados":0,"total_litros":0,"total_km":0,
            "utilizacion_promedio":0,"fuente_distancias":self.dist_src},
            "no_planificados":[{"code":p["code"],"nombre":p["nombre"],"motivo":"Sin solucion"} for p in self.pedidos],
            "alertas":self.alertas}

# ═══════════════════════════════════════════════════


def calcular_ruteo_manual():
    """Ruteo manual 910 con OSRM para km reales por carretera."""
    ag = {}
    for p in PEDIDOS_910:
        c = p["camion"]
        if c not in ag:
            ag[c] = {"camion_id":c,
                "camion_tipo":CAMIONES_MAP.get(c,{}).get("tipo","??"),
                "camion_capacidad":CAMIONES_MAP.get(c,{}).get("capacidad",0),
                "horario":p["horario"],"isla":p["isla"],"pedidos":[]}
        ag[c]["pedidos"].append(p)

    # Recoger TODOS los puntos para una sola llamada OSRM
    all_locs = [(PLANTA["lat"], PLANTA["lon"])]
    all_peds = []
    for cid, info in ag.items():
        for p in info["pedidos"]:
            all_peds.append(p)
            all_locs.append((p["lat"], p["lon"]))

    # Mapa code -> indice en all_locs (0 = planta)
    c2i = {}
    for i, p in enumerate(all_peds):
        c2i[p["code"]] = i + 1

    # OSRM tabla de distancias (una sola llamada para todos los puntos)
    od, _ = osrm_table(all_locs)
    src = "osrm" if od else "haversine"

    def gdist(fc, tc):
        """Distancia en km entre dos puntos via OSRM o haversine."""
        if od:
            fi = 0 if fc == "_P" else c2i.get(fc, 0)
            ti = c2i.get(tc, 0)
            return od[fi][ti] / 1000
        else:
            if fc == "_P":
                la1, lo1 = PLANTA["lat"], PLANTA["lon"]
            else:
                pp = next(x for x in all_peds if x["code"] == fc)
                la1, lo1 = pp["lat"], pp["lon"]
            pp2 = next(x for x in all_peds if x["code"] == tc)
            return haversine(la1, lo1, pp2["lat"], pp2["lon"])

    def gdist_planta(fc):
        """Distancia en km de un punto a la planta."""
        if od:
            return od[c2i.get(fc, 0)][0] / 1000
        pp = next(x for x in all_peds if x["code"] == fc)
        return haversine(pp["lat"], pp["lon"], PLANTA["lat"], PLANTA["lon"])

    res = []
    for cid, info in ag.items():
        peds = info["pedidos"]
        litros = sum(p["litros"] for p in peds)
        cap = info["camion_capacidad"]
        util = round((litros / cap) * 100, 1) if cap else 0
        paradas = []
        km = 0.0
        prev = "_P"
        for idx, p in enumerate(peds):
            t = gdist(prev, p["code"])
            km += t
            paradas.append({
                "orden": idx + 1,
                "code": p["code"],
                "nombre": p["nombre"],
                "litros": p["litros"],
                "productos": p["productos"],
                "distancia_tramo": round(t, 2),
                "km_acumulado": round(km, 2),
                "prioridad": p["prioridad"],
                "obs": p.get("obs", ""),
                "lat": p["lat"],
                "lon": p["lon"],
                "cliente_size": p.get("cliente_size", "GR")
            })
            prev = p["code"]
        kr = gdist_planta(prev) if peds else 0
        res.append({
            "camion_id": cid,
            "camion_tipo": info["camion_tipo"],
            "camion_capacidad": info["camion_capacidad"],
            "horario": info["horario"],
            "isla": info["isla"],
            "metricas": {
                "litros_total": litros,
                "utilizacion_pct": util,
                "km_ruta": round(km, 2),
                "km_retorno": round(kr, 2),
                "km_total": round(km + kr, 2),
                "paradas": len(peds),
                "fuente_distancias": src
            },
            "paradas": paradas
        })
    tl = sum(r["metricas"]["litros_total"] for r in res)
    tk = sum(r["metricas"]["km_total"] for r in res)
    au = round(np.mean([r["metricas"]["utilizacion_pct"] for r in res]), 1)
    return {
        "rutas": res,
        "metricas_globales": {
            "total_pedidos": len(PEDIDOS_910),
            "camiones_usados": len(res),
            "total_litros": tl,
            "total_km": round(tk, 2),
            "utilizacion_promedio": au,
            "fuente_distancias": src
        }
    }

# ═══════════════════════════════════════════════════
@app.route('/')
def index(): return send_from_directory('static','index.html')
@app.route('/api/planta')
def api_planta(): return jsonify(PLANTA)
@app.route('/api/camiones')
def api_camiones(): return jsonify(CAMIONES)
@app.route('/api/pedidos')
def api_pedidos(): return jsonify(PEDIDOS_910)
@app.route('/api/productos')
def api_productos(): return jsonify(PRODUCTOS)
@app.route('/api/ruteo910')
def api_ruteo910(): return jsonify(calcular_ruteo_manual())
@app.route('/api/optimizar', methods=['POST'])
def api_optimizar():
    tl = flask_request.args.get('time_limit',30,type=int)
    return jsonify(RutaOptimizer(PEDIDOS_910, CAMIONES, time_limit=tl).optimizar())
@app.route('/api/comparar')
def api_comparar():
    manual = calcular_ruteo_manual()
    opt = RutaOptimizer(PEDIDOS_910, CAMIONES, time_limit=30).optimizar()
    mm, om = manual["metricas_globales"], opt["metricas_globales"]
    return jsonify({"manual":manual,"optimizado":opt,"diferencias":{
        "camiones":om["camiones_usados"]-mm["camiones_usados"],
        "km":round(om["total_km"]-mm["total_km"],2),
        "km_pct":round(((om["total_km"]-mm["total_km"])/mm["total_km"])*100,1) if mm["total_km"] else 0,
        "utilizacion_promedio":round(om["utilizacion_promedio"]-mm["utilizacion_promedio"],1),
        "pedidos_no_asignados":om.get("pedidos_no_planificados",0)}})

if __name__ == '__main__':
    print("="*60); print("  RutaAI v3.1 — OR-Tools + OSRM"); print("  http://localhost:5005"); print("="*60)
    app.run(host='0.0.0.0', port=5005, debug=True)
