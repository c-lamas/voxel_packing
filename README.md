# 3D Irregular Packing Solver Documentation

## Project Overview

This repository contains the C++ code that implements the algorithms described in the article:

C.Lamas-Fernandez, A. Martinez-Sykora, J. Bennell, _Voxel-based solution approaches to the 3D irregular packing problem_, 2021

It implements a number of algorithms that aim to pack three dimensional irregular items (discretised in voxel representation) in a three dimensional container where two dimensions are fixed and one is open.

## Code Compilation

### Windows

The compilation in Windows has been tested with Microsoft Visual Studio's command line `cl.exe` tool. It requires `cplex` to be installed in `<CPLEX_FOLDER>`. The command below can be used with `cplex 12.8`:

```bash
cl /EHsc /W2 /DIL_STD /Ox /MD /I "<CPLEX_FOLDER>concert\include" /I "<CPLEX_FOLDER>cplex\include" *.cc cplex1280.lib ilocplex.lib concert.lib /link /LIBPATH:"<CPLEX_FOLDER>cplex\lib\x64_windows_vs2017\stat_mda" /LIBPATH:"<CPLEX_FOLDER>concert\lib\x64_windows_vs2017\stat_mda"
```

### Linux

The compilation in Linux has been tested with `gcc 6.1.0` and `cplex 12.6.1`. If cplex is installed in `<CPLEX_FOLDER>` the command below can be used to compile the code (from the `src` folder):

```bash
g++ -std=c++11 -fpermissive -DIL_STD -I <CPLEX_FOLDER>/concert/include -I <CPLEX_FOLDER>/cplex/include *.cc -O2 -fPIC -lilocplex -lconcert -lcplex -lm -lpthread -L <CPLEX_FOLDER>/cplex/lib//x86-64_linux/static_pic/ -L <CPLEX_FOLDER>/concert/lib/x86-64_linux/static_pic
```

## Problem Instances

The code works with voxelised representations of items in the `.binvox` format. You can learn more about this format and how to convert 3D mesh models to it in [Patrick Min's website](https://www.patrickmin.com/binvox/).

The actual datasets used in the article can be accessed from the [ESICUP website](https://www.euro-online.org/websites/esicup/data-sets/).

The data instances are given in `.txt` files that follow the following format:

```
CONTAINER	sizeX	sizeY	-1
P1_filename.binvox	Number_of_times_P1_is_included
P2_filename.binvox	Number_of_times_P2_is_included
...
```

The size of the container is in "metric" units (as opposed to number of voxels), and independent of the voxelisation of the pieces. The actual match between these units and the voxel size is controlled by a `resolution` parameter.

## Core Concepts

The core of the application revolves around the following classes:

*   **`CONTAINER`**: Represents the three-dimensional container where items are packed.
*   **`INSTANCE`**: Represents a problem instance, including the container and the items to be packed.
*   **`PACKING_LAYOUT`**: Represents a potential solution, including the placement of each item. This class also contains the implementation of the packing algorithms.
*   **`NEIGHBOURHOOD`**: Represents the neighbourhood of a solution, used by the metaheuristic algorithms.

## Algorithms

The main algorithms are implemented in the following methods of the `PACKING_LAYOUT` class:

### Iterated Local Search

*   **File**: `3dpack.cc`
*   **Relevant functions**:
    ```c++
    void PACKING_LAYOUT::ils()
    ```

### Iterated Tabu Search

*   **File**: `3dpack.cc`
*   **Relevant functions**:
    ```c++
    void PACKING_LAYOUT::its()
    void PACKING_LAYOUT::its(int lob, int upb)
    ```

### Variable Neighbourhood Search

*   **File**: `3dpack.cc`
*   **Relevant functions**:
    ```c++
    void PACKING_LAYOUT::ivns()
    void PACKING_LAYOUT::ivns(int lob, int upb)
    ```
    *   Note: The code often refers to this method as _Iterated_ Variable Neighbourhood Search and its acronym, ivns.

## Usage

The application is run from the command line, with the following arguments:

```bash
./3dpack <options_file> [run_id]
```

*   **`<options_file>`**: A configuration file that specifies the parameters for the packing algorithm. If not provided, the application will look for a file named `packing.conf` in the current directory.
*   **`[run_id]`**: An optional identifier for the run. This ID will be appended to the output files.

### Configuration File

The configuration file is a plain text file with the following format:

```
<parameter> <value>
```

The following parameters are supported:

*   **`file`**: The path to the problem instance file.
*   **`method`**: The packing algorithm to use.
*   **`resolution`**: The resolution of the voxelization.
*   **`maxTime`**: The maximum time in seconds for the algorithm to run.
*   **`tabuSize`**: The size of the tabu list for the tabu search algorithm.
*   **`idOfRun`**: An identifier for the run.
*   **`itsIterationMultiplier`**: The multiplier for the number of iterations in the iterated tabu search.
*   **`itsDecreaseMultiplier`**: The multiplier for the decrease in the iterated tabu search.
*   **`probChange`**: The probability of changing the placement rule.
*   **`sat0`**: The initial temperature for the simulated annealing algorithm.
*   **`satype`**: The type of simulated annealing to use.
*   **`doCompaction`**: Whether to perform compaction.
*   **`maxIters`**: The maximum number of iterations.
*   **`maxKicks`**: The maximum number of kicks for the iterated local search.
*   **`fitnessTypePar`**: The fitness type to use.
*   **`fitnessString`**: The fitness string to use.
*   **`maxPerturbations`**: The maximum number of perturbations.
*   **`initDelta`**: The initial delta for the compaction algorithm.
*   **`deltaPumps`**: The number of delta pumps for the compaction algorithm.
*   **`HCtype`**: The type of hill climbing to use.
*   **`nfvfile`**: The path to the NFV file.
*   **`solutionFile`**: The path to the solution file.
*   **`oscillationMode`**: The oscillation mode to use.
*   **`decPercentage`**: The decrease percentage for the strategic oscillation.
*   **`int1`**: An integer parameter.
*   **`int2`**: An integer parameter.
*   **`int3`**: An integer parameter.
*   **`double1`**: A double parameter.
*   **`double2`**: A double parameter.
*   **`double3`**: A double parameter.
*   **`vLoadNFV`**: Whether to load the NFV file.
*   **`vleadString`**: The lead string for the NFV file.
*   **`vfirstFile`**: The first file to use for the NFV.
*   **`vlastFile`**: The last file to use for the NFV.
*   **`modelBoxOverlap`**: The model box overlap.
*   **`modelBoxNonOverlap`**: The model box non-overlap.
*   **`modelMaxOverlapPairs`**: The maximum number of overlap pairs for the model.
*   **`randomSeed`**: The random seed to use.

## Output

The application generates a solution file with the `.psol` extension. The file contains the following information:

*   The elapsed time.
*   The number of overlaps.
*   The packing height.
*   The resolution.
*   The method used.
*   The number of pieces.
*   The number of original pieces.
*   The indices of each piece.
*   The instance pieces.
*   The instance demands.
*   The instance order.
*   The placement rules.

## Dependencies

*   **CPLEX**: The IBM ILOG CPLEX Optimizer is required for the compilation and execution of the code.
