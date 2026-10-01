# phone1515 RTD-TC Processing Design

## Goal

Configure and process the local `phone1515` dataset using the established RTD-TC setup in `phone/rtdtc.yaml`, then evaluate and plot the result against the reference trajectory supplied with the dataset.

## Approach

Create a dataset-local `phone1515/rtdtc.yaml` based on `phone/rtdtc.yaml`. The source rover log is RINEX 3.01 with a nonstandard integer clock field appended to epoch records; the project decoder rejects versions below 3.02. Preserve that source and create a compatible RINEX 3.05 working copy at `phone1515/gnss_log.25o` for the configured rover input. Change only dataset and output paths in the copied config:

- Rover source observations: `phone1515/gnss_log.obs`
- Rover solver observations: `phone1515/gnss_log.25o`
- Base observations: `phone1515/base.25o`
- Navigation data: `phone1515/Test2400_R_20252400000_01D_MN.rnx`
- IMU data: `phone1515/phone_imu_euroc.csv`
- Output directory: `phone1515/output`

Keep the RTD-TC mode, signal selection, sensor noise settings, and all other tuned parameters from `phone/rtdtc.yaml`. Preserve its `gnss.rb` ECEF base coordinates exactly, as requested. Run from the repository root so the configured relative paths resolve consistently.

## Evaluation and plots

Use `phone1515/hm4ref.pos` as the reference. Match results by GPS week and nearest integer second, and restrict statistics and plots to the time overlap between the reference and RTD-TC output. Produce a concise ENU error summary, an ENU error-versus-time plot, and a reference-versus-solution trajectory plot. Save the evaluation helper and generated plots under `phone1515`, keeping the existing `phone` configuration, scripts, and outputs unchanged.

## Completion criteria

- The local config points to the four `phone1515` dataset inputs, including the compatible rover working copy, and writes RTD-TC output under `phone1515/output`.
- The configured base ECEF coordinates exactly match `phone/rtdtc.yaml`.
- The RTD-TC run produces a nonempty `.rslt` file.
- Evaluation reports matched reference epochs and produces both plots under `phone1515/plot`.

## Scope

This is a local dataset-processing workflow. No solver behavior or shared `phone` workflow changes are part of this design. The `phone1515` directory is locally Git-ignored as requested.
