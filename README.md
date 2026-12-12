# Sweep's little case
## Description
Sweep's little case is a parametrically designed
carrying case for the ferris sweep based on a
numerically optimized design
which is meant to allow for the case
to slide in and out with
ease while taking the
minimal amount of space using an
area sweep calculation of the path of the case.

Although it is theoretically possible to use a top opening design
to reduce the size to the size of the keyboard, in practice
it would take a lot of space due to the need for a strong hinge / closing mechanism
where in this design a small printed card is used to close the case which can be easily
replaced and modified, and the rest body of the case is a single piece
which makes it stronger for the same size

## Usage
```
$ uv run case -h
    usage: case [-h] [--out OUT] {sweep,check,build,show} ...
    
    Build the keyboard case and its sliding lid.
    
    positional arguments:
      {sweep,check,build,show}
        sweep               optimize the path out of the case and draw it (out/sweep.svg, out/sweep.gif)
        check               check the design rules and the fit
        build               export parts (the lid comes laid flat for printing)
        show                show a part in the OCP CAD Viewer
    
    options:
      -h, --help            show this help message and exit
      --out OUT             folder for output files (default: out)
```

## Photos
![optimized path](photos/sweep.gif)
