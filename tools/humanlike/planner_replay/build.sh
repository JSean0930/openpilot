#!/bin/bash
# Build the long MPC acados solver inside a repo checkout, without scons/msgq.
# usage: build.sh <repo_checkout> <python>
set -e
R=$(cd "$1" && pwd -P); PY=${2:-python3}; HERE=$(cd "$(dirname "$0")" && pwd)
D=$R/openpilot/selfdrive/controls/lib/longitudinal_mpc_lib
q() { $PY -c "import acados;print(acados.$1)"; }
ACI=$(q INCLUDE_DIR); ACL=$(q LIB_DIR); ACT=$(q TEMPLATE_DIR)
cd $D && rm -rf c_generated_code acados_ocp_long.json acados_ocp_solver_pyx.so
ACADOS_SOURCE_DIR=$(q DIR) ACADOS_PYTHON_INTERFACE_PATH=$ACT TERA_PATH=$(q TERA_PATH) PYTHONPATH=$R:$(cd $R/opendbc_repo && pwd -P):$HERE \
  $PY -c "import stubs, runpy; runpy.run_path('long_mpc.py', run_name='__main__')" > $D/gen.log 2>&1 || { tail -20 $D/gen.log; exit 1; }
G=c_generated_code
SRC="$G/acados_solver_long.c $(ls $G/long_model/*.c $G/long_cost/*.c $G/long_constraints/*.c | grep -v "/\._" | tr '\n' ' ')"
INC="-I$ACI -I$ACI/acados -I$ACI/blasfeo/include -I$ACI/hpipm/include -I$ACI/qpOASES_e -I$G"
if [ "$(uname)" = Darwin ]; then SOEXT=dylib; PYLD="-undefined dynamic_lookup"; CC=${CC:-clang}; else SOEXT=so; PYLD=""; CC=${CC:-gcc}; fi
$CC -O2 -shared -fPIC -DACADOS_WITH_QPOASES -w $INC $SRC -L$ACL -lacados -lhpipm -lblasfeo -lqpOASES_e -lm -Wl,-rpath,$ACL \
  -o $G/libacados_ocp_solver_long.$SOEXT
[ "$(uname)" = Darwin ] && install_name_tool -id @rpath/libacados_ocp_solver_long.dylib $G/libacados_ocp_solver_long.dylib
$PY -m cython -3 -o $G/acados_ocp_solver_pyx.c -I $G -I $ACT $ACT/acados_ocp_solver_pyx.pyx > /dev/null
NPI=$($PY -c "import numpy;print(numpy.get_include())"); PYI=$($PY -c "import sysconfig;print(sysconfig.get_paths()['include'])")
$CC -O2 -shared -fPIC -w $INC -I$NPI -I$PYI $G/acados_ocp_solver_pyx.c -L$G -lacados_ocp_solver_long -L$ACL -lacados -lhpipm -lblasfeo -lqpOASES_e \
  $PYLD -Wl,-rpath,$D/$G -Wl,-rpath,$ACL -o acados_ocp_solver_pyx.so
echo built $D
