# A vehicle's CPF fleet, latched on /<vehicle>/cpf/fleet. An empty fleet means
# the vehicle is in no fleet.
string fleet
# The fleet's vehicles in topology order, e.g. [mred0, myellow1, mblack2].
string[] members
# Row-major binary NxN matrix over members. A[i,j]=1 means members[i] uses members[j].
int64[] adjacency_matrix
