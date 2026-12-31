"""Make an auditable build copy. Never edit the pinned archive."""
from pathlib import Path
from shutil import copyfile
src=Path('../../third_party/Fast-Racing/src/plan_manage/include/se3gcopter')
dest=Path('build/se3gcopter')
dest.mkdir(parents=True,exist_ok=True)
for name in ['trajectory','root_finder','lbfgs','sdlp','quickhull','geoutils','se3gcopter_cpu']:
    header=src/(name+'.hpp')
    copyfile(header,dest/header.name)
def change(file,before,after):
    path=dest/file
    text=path.read_text()
    assert text.count(before)==1, (file,before)
    path.write_text(text.replace(before,after))
change('geoutils.hpp','const Eigen::Vector3d &r)\n    {\n        return l(0)',
       'const Eigen::Vector3d &r) const\n    {\n        return l(0)')
# Leave every configured objective and convergence parameter intact. The default
# solver otherwise has no iteration limit, even on non-converging inputs.
change('se3gcopter_cpu.hpp','lbfgs::lbfgs_optimize(dimFreeT + dimFreeP,',
       'lbfgs_params.max_iterations = 4096;\n        int status = lbfgs::lbfgs_optimize(dimFreeT + dimFreeP,')
change('se3gcopter_cpu.hpp','&lbfgs_params);\n\n        forwardT',
       '&lbfgs_params);\n        if (status == lbfgs::LBFGSERR_MAXIMUMITERATION) { delete[] x; throw std::runtime_error("iteration limit"); }\n\n        forwardT')
