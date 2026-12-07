import type { ReactNode } from "react";
import clsx from "clsx";
import Link from "@docusaurus/Link";
import useDocusaurusContext from "@docusaurus/useDocusaurusContext";
import useBaseUrl from "@docusaurus/useBaseUrl";
import Layout from "@theme/Layout";
// import HomepageFeatures from '@site/src/components/HomepageFeatures';
import Heading from "@theme/Heading";

import styles from "./index.module.css";

function HomepageHeader() {
    const { siteConfig } = useDocusaurusContext();
    const bannerImage = useBaseUrl("/img/banner.webp");
    return (
        <header
            className={styles.heroBanner}
            style={{ backgroundImage: `url("${bannerImage}")` }}
        >
            <div className={styles.heroContainer}>
                <div className={styles.projectCard}>
                    <Heading as="h1" className={styles.projectTitle}>
                        {siteConfig.title}
                    </Heading>
                    <p className={styles.projectSubtitle}>
                        {siteConfig.tagline}
                    </p>
                    <div className={styles.buttons}>
                        <Link
                            className="button button--primary button--lg"
                            to="/docs/intro/"
                        >
                            Explore the Documentation
                        </Link>
                    </div>
                </div>
            </div>
        </header>
    );
}

export default function Home(): ReactNode {
    const { siteConfig } = useDocusaurusContext();
    return (
        <Layout
            title={`${siteConfig.title}`}
            description="Description will go into a meta tag in <head />"
        >
            <HomepageHeader />
            <main>{/* <HomepageFeatures /> */}</main>
        </Layout>
    );
}
