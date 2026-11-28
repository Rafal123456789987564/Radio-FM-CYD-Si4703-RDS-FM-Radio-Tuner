# GitHub release checklist

Suggested repository name: `CYD-FM-Radio`.

1. Confirm rights to all contributed source and approve proposed GPL-3.0-only license. Review dependencies and required notices. Add copyright attribution as appropriate.
2. Check the package for personal network names, credentials, logs and EEPROM dumps. No personal runtime logs or binaries are included.
3. Create an empty **private** GitHub repository first. Extract this ZIP, open its root in PowerShell, and run:

```powershell
git init -b main
git add .
git commit -m "Initial source release V64"
git remote add origin https://github.com/YOUR_ACCOUNT/CYD-FM-Radio.git
git push -u origin main
```

4. Check GitHub Actions results for both build variants. Test FM, calibration, FFT, RDS/stereo and internet radio on hardware. Resolve outstanding issues and document test status.
5. Change repository visibility to public only after review. Optionally create release/tag `v64.0` and attach the PDF. Do not label it a stable or fully tested release. If distributing firmware binaries, comply with dependency license/source obligations.

Repository not created or published by this package. No authentication or account data is embedded.
