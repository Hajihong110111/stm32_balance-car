from pathlib import Path
import os, subprocess, zipfile, ctypes, secrets
if os.name=="nt": ctypes.windll.kernel32.SetErrorMode(3)
root=Path(__file__).resolve().parent
os.chdir(root)
sdk=root.parent/'build'/'ble-sdk'
out=sdk/'out'
out.mkdir(exist_ok=True)
jdk=Path(os.environ.get('PILOT_JDK','C:/Program Files/Java/jdk-26.0.1'))/'bin'
tools=sdk/'tools/android-15'
android=sdk/'platform/android-35/android.jar'
def run(*args):
    subprocess.run(list(map(str,args)),check=True)
java=jdk/'java.exe'
tool=tools/'aapt2.exe'
classes=out/'classes'
classes.mkdir(exist_ok=True)
run(tool,'compile','--dir','res','-o',out/'res.zip')
run(tool,'link','-I',android,'--manifest','AndroidManifest.xml','-o',out/'raw.apk',out/'res.zip')
run(jdk/'javac.exe','-encoding','UTF-8','--release','8','-cp',android,'-d',classes,'Pilot.java','Drive.java','Terminal.java','Commands.java','Scope.java','Stream.java')
run(java,'-cp',tools/'lib/d8.jar','com.android.tools.r8.D8','--min-api','26','--lib',android,'--output',out,*classes.rglob('*.class'))
with zipfile.ZipFile(out/'raw.apk','a',zipfile.ZIP_DEFLATED) as z:z.write(out/'classes.dex','classes.dex')
run(tools/'zipalign.exe','-f','4',out/'raw.apk',out/'aligned.apk')
key=sdk/'pilot.p12'
pw=sdk/'local.pass'
if not key.exists():
    pw.write_text(secrets.token_hex(24))
    run(jdk/'keytool.exe','-genkeypair','-alias','pilot','-keystore',key,'-storepass:file',pw,'-keyalg','RSA','-keysize','3072','-validity','7300','-dname','CN=Pilot Local')
sign=[java,'-jar',tools/'lib/apksigner.jar']
run(*sign,'sign','--ks',key,'--ks-pass','file:'+str(pw),'--v4-signing-enabled','false','--out','Pilot.apk',out/'aligned.apk')
run(*sign,'verify','--verbose','Pilot.apk')
run(tool,'dump','badging','Pilot.apk')
