# Wheel-legged Robot

This project is developed by Tianzong Cheng, Yanghui Ding, Tianzhe Yang.

## Eigen

MicroLIB is disabled to adapt to Eigen library. Keil debug stops at:
```
0x08002A84 BEAB      BKPT          0xAB
```
This seems to be something related to semihosting. Since semihosting is not used in our project, I solved this problem by disabling semihosting. Check out [the detailed solution](https://mklimenko.github.io/english/2018/11/02/disable-semihosting/).

## Future development

Updated on 2024/8/24

- [ ] Eigen library is too large, we need to replace it with a smaller library.
- [ ] The pose recovery feature has too much redundant code, we need to refactor it.
- [ ] The feature of calculating slope using TOF sensor is not stable becuase of the bad performance of TOF sensor itself. Consider testing different TOF sensors to see whether the performance can be improved.
