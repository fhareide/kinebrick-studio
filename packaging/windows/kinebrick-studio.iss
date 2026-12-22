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

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked

[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[InstallDelete]
; An update replaces the shipped data and the renderer wholesale (the user's own edits are in AppData).
Type: filesandordirs; Name: "{app}\data"
Type: filesandordirs; Name: "{app}\render"

[Icons]
Name: "{autoprograms}\Kinebrick Studio"; Filename: "{app}\kinebrick-studio.exe"
Name: "{autodesktop}\Kinebrick Studio"; Filename: "{app}\kinebrick-studio.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\kinebrick-studio.exe"; Description: "{cm:LaunchProgram,Kinebrick Studio}"; Flags: nowait postinstall skipifsilent
