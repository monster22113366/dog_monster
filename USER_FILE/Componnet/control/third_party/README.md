# OSQP generated source

The osqp directory is copied byte-for-byte from
S04_Research_and_ARM_Deployment.zip at S04_Research/experiment/third_party/osqp/.
The research used OSQP wheel 1.1.1 and generated C kernel 1.0.0 with the built-in
QDLDL backend, Embedded Mode 2 and binary32. The upstream notices and Apache
license are included in osqp/OSQP_WHEEL_LICENSE.txt and the source headers.

The workspace is a single instance. P has 36 CSC upper-triangle elements in
ascending row order within each column. Each A column has the six consecutive
constraint rows for its leg, for 48 elements. The sibling adapter owns matrix
updates, vector updates, solver status, candidate checks and reset semantics.
The MCU and native tests build from these same sources. The research archive
contains the original generator and standalone ARM verification fixture.
