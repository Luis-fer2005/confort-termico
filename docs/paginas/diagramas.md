@page diagramas Diagramas del sistema

@section diag_estados Máquina de estados

La máquina tiene 7 estados y 14 transiciones (ver ::State e ::Input).
Desde PMV_ALTO y PMV_BAJO se vuelve a MONITOR cuando pasan 6 s o cuando la
sala queda vacía (sale la última persona o se pulsa la tecla D).

@image html Maquinas_Estado.jpeg "Máquina de estados del sistema" width=90%

@section diag_flujo Diagrama de flujo

Recorrido del programa: la primera persona entra con tarjeta y clave; con la
sala ocupada, otras personas entran o salen pasando su tarjeta mientras se
sigue regulando con el promedio de los límites de PMV de los presentes.

@image html diagrama_flujo.png "Diagrama de flujo del software" width=75%
