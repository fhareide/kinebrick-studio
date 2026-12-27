; Per-user Windows installer (Inno Setup 6): installs into %LOCALAPPDATA%\Programs\Kinebrick Studio
; with no admin prompt, a Start menu entry and an uninstaller. Settings, caches and the user's own
; part data live in %APPDATA% / %LOCALAPPDATA% and are kept on uninstall.
;
; Built by release.yml, or by hand after packaging the portable folder (SourceDir absolute, or
; relative to this script; the installer lands in dist\):
;   ISCC /DAppVersion=0.1.0 /DSourceDir=G:\...\dist\kinebrick-studio-0.1.0-windows-x86_64 /DOutputBase=kinebrick-studio-0.1.0-windows-x86_64-setup packaging\windows\kinebrick-studio.iss

#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
#ifndef SourceDir
  #error Pass /DSourceDir=<the portable package folder>
#endif
#ifndef OutputBase
  #define OutputBase "kinebrick-studio-setup"
#endif

[Setup]
AppId={{2150DB6F-B3F3-4492-9C1A-722A3518B05D}
AppName=Kinebrick Studio
AppVersion={#AppVersion}
AppPublisher=Fredrik Hareide
AppPublisherURL=https://github.com/fhareide/kinebrick-studio
DefaultDirName={autopf}\Kinebrick Studio
DefaultGroupName=Kinebrick Studio
DisableProgramGroupPage=yes
; Per user: {autopf} is %LOCALAPPDATA%\Programs; an admin may still choose all users.
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
SetupIconFile=..\..\crates\kb_app\assets\logo\kinebrick-studio.ico
UninstallDisplayIcon={app}\kinebrick-studio.exe
OutputDir=..\..\dist
OutputBaseFilename={#OutputBase}
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
; Explorer looks at the file types again after installing.
ChangesAssociations=yes

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[InstallDelete]
; An update replaces the shipped data and the renderer wholesale (the user's own edits are in AppData).
Type: filesandordirs; Name: "{app}\data"
Type: filesandordirs; Name: "{app}\render"

[Registry]
; Offers the app for .ldr and .mpd files: in Open with, and in Settings > Apps > Default apps, where
; it can be made the default. The current default is left as it is. HKA: this user, or everyone.
Root: HKA; Subkey: "Software\Classes\KinebrickStudio.Model"; ValueType: string; ValueName: ""; ValueData: "LDraw model"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\KinebrickStudio.Model\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\kinebrick-studio.exe,0"
Root: HKA; Subkey: "Software\Classes\KinebrickStudio.Model\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\kinebrick-studio.exe"" ""%1"""
Root: HKA; Subkey: "Software\Classes\.ldr\OpenWithProgids"; ValueType: string; ValueName: "KinebrickStudio.Model"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.mpd\OpenWithProgids"; ValueType: string; ValueName: "KinebrickStudio.Model"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Kinebrick Studio"; Flags: uninsdeletekeyifempty
Root: HKA; Subkey: "Software\Kinebrick Studio\Capabilities"; ValueType: string; ValueName: "ApplicationName"; ValueData: "Kinebrick Studio"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Kinebrick Studio\Capabilities"; ValueType: string; ValueName: "ApplicationDescription"; ValueData: "Build and simulate LEGO Technic models"
Root: HKA; Subkey: "Software\Kinebrick Studio\Capabilities\FileAssociations"; ValueType: string; ValueName: ".ldr"; ValueData: "KinebrickStudio.Model"
Root: HKA; Subkey: "Software\Kinebrick Studio\Capabilities\FileAssociations"; ValueType: string; ValueName: ".mpd"; ValueData: "KinebrickStudio.Model"
Root: HKA; Subkey: "Software\RegisteredApplications"; ValueType: string; ValueName: "Kinebrick Studio"; ValueData: "Software\Kinebrick Studio\Capabilities"; Flags: uninsdeletevalue

[Icons]
Name: "{autoprograms}\Kinebrick Studio"; Filename: "{app}\kinebrick-studio.exe"
Name: "{autodesktop}\Kinebrick Studio"; Filename: "{app}\kinebrick-studio.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\kinebrick-studio.exe"; Description: "{cm:LaunchProgram,Kinebrick Studio}"; Flags: nowait postinstall skipifsilent
